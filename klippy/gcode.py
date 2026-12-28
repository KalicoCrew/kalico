# Parse gcode commands
#
# Copyright (C) 2016-2024  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import collections
import contextlib
import logging
import os
import re
import shlex
from typing import TYPE_CHECKING, ContextManager, Iterator, Protocol

from . import mathutil
from .reactor import ReactorCompletion

if TYPE_CHECKING:
    from .reactor import ReactorMutex


class CommandError(Exception):
    pass


class WaitInterruption(CommandError):
    pass


class InterruptToken(ReactorCompletion):
    def __init__(self, reactor, is_shutdown):
        super().__init__(reactor)
        self._is_shutdown = is_shutdown

    def _check_shutdown(self):
        if self._is_shutdown():
            raise WaitInterruption("Printer is shutdown")

    def interrupt(self, error=None):
        if not self.test():
            self.complete(True if error is None else error)

    def wait_while(self, condition_cb, error_on_cancel=True, interval=1.0):
        """Wait for a condition or interruption."""
        while True:
            self._check_shutdown()
            if self.test():
                result = self.wait()
                if isinstance(result, Exception):
                    raise result
                if error_on_cancel:
                    raise WaitInterruption("Command interrupted")
                return
            eventtime = self.reactor.monotonic()
            waiting = condition_cb(eventtime)
            self._check_shutdown()
            if not waiting:
                return
            self.wait(eventtime + interval)

    def sleep(self, duration, error_on_cancel=True):
        """Sleep until the duration elapses or an interruption occurs."""
        deadline = self.reactor.monotonic() + duration
        return self.wait_while(
            lambda eventtime: eventtime < deadline, error_on_cancel, duration
        )


Coord = collections.namedtuple("Coord", ("x", "y", "z", "e"))


class GCodeContextManager:
    # A class, not a generator: entered for every line of a print
    __slots__ = ("_context", "_release_on_exit")

    def __init__(self, context: GCodeContext):
        self._context = context

    def __enter__(self) -> GCodeContext:
        self._release_on_exit = not self._context.owns_mutex()
        return self._context

    def __exit__(self, *exc_info) -> None:
        if self._release_on_exit and self._context.owns_mutex():
            self._context.release_mutex()


class GCodeContext(Protocol):
    def get_root(self) -> GCodeContext: ...

    def is_nested(self) -> bool:
        return self.get_root() is not self

    def get_mutex(self) -> ReactorMutex: ...
    def owns_mutex(self) -> bool: ...
    def acquire_mutex(self) -> None: ...
    def release_mutex(self) -> None: ...

    def release(self) -> ContextManager[None]:
        return self.get_root().release()

    def manage(self) -> ContextManager[GCodeContext]:
        return GCodeContextManager(self)


class GCodeContextRoot(GCodeContext):
    def __init__(self, mutex: ReactorMutex):
        self._mutex = mutex
        self._owns_mutex = False

    def get_root(self) -> GCodeContext:
        return self

    def get_mutex(self) -> ReactorMutex:
        return self._mutex

    def owns_mutex(self) -> bool:
        return self._owns_mutex

    def acquire_mutex(self) -> None:
        if not self._owns_mutex:
            self._mutex.__enter__()
            self._owns_mutex = True

    def release_mutex(self) -> None:
        mutex = self._mutex
        if not self._owns_mutex:
            raise CommandError("This G-code context does not own the mutex")
        self._owns_mutex = False
        mutex.__exit__(None, None, None)

    @contextlib.contextmanager
    def release(self) -> Iterator[None]:
        if not self._owns_mutex:
            raise CommandError(
                "G-code lock can only be released by its dispatched handler"
            )
        self.release_mutex()
        try:
            yield
        finally:
            self.acquire_mutex()


class GCodeContextInteractive(GCodeContextRoot):
    def __init__(self, mutex: ReactorMutex, handoff):
        super().__init__(mutex)
        self._handoff = handoff

    @contextlib.contextmanager
    def release(self) -> Iterator[None]:
        with super().release():
            if not self._handoff.test():
                self._handoff.complete(None)
            yield


class GCodeContextScope(GCodeContext):
    def __init__(self, context: GCodeContext, interrupt_token: InterruptToken):
        self._context = context
        self._root = context.get_root()
        self._interrupt_token = interrupt_token
        self._valid = True

    def get_interrupt_token(self) -> InterruptToken:
        return self._interrupt_token

    def get_root(self) -> GCodeContext:
        return self._root

    def is_nested(self) -> bool:
        parent = self._context
        return parent is not self._root or parent.is_nested()

    def get_mutex(self) -> ReactorMutex:
        return self._root.get_mutex()

    def _check_valid(self) -> None:
        if not self._valid:
            raise CommandError("This G-code command context is no longer valid")

    def owns_mutex(self) -> bool:
        self._check_valid()
        return self._root.owns_mutex()

    def acquire_mutex(self) -> None:
        self._check_valid()
        self._root.acquire_mutex()

    def release_mutex(self) -> None:
        self._check_valid()
        self._root.release_mutex()

    @contextlib.contextmanager
    def release(self) -> Iterator[None]:
        self._check_valid()
        with self._root.release():
            yield

    def invalidate(self) -> None:
        self._valid = False


class GCodeContextLegacy(GCodeContext):
    def __init__(self, mutex: ReactorMutex):
        self._mutex = mutex

    def get_root(self) -> GCodeContext:
        return self

    def is_nested(self) -> bool:
        return True

    def get_mutex(self) -> ReactorMutex:
        return self._mutex

    def owns_mutex(self) -> bool:
        return self._mutex.test()

    def acquire_mutex(self) -> None:
        raise CommandError("A legacy G-code context cannot acquire the mutex")

    def release_mutex(self) -> None:
        raise CommandError("A legacy G-code context cannot release the mutex")

    def release(self) -> ContextManager[None]:
        raise CommandError(
            "G-code lock can only be released by its dispatched handler"
        )


class GCodeCommand:
    error = CommandError
    wait_interrupted = WaitInterruption

    def __init__(
        self,
        gcode,
        command,
        commandline,
        params,
        ack_callback,
        context: GCodeContextScope,
    ):
        self._gcode = gcode
        self._command = command
        self._commandline = commandline
        self._params = params
        self._ack_callback = ack_callback
        self._context = context
        # Method wrappers
        self.respond_info = gcode.respond_info
        self.respond_raw = gcode.respond_raw

    def create_subcommand(self, command, commandline, params):
        """Create a command sharing this handler's execution scope."""
        self._context._check_valid()
        return self._gcode.create_gcode_command(
            command,
            commandline,
            params,
            context=self._context,
        )

    def with_new_context(self, gcmd):
        """Copy this command using another command's execution scope."""
        return gcmd.create_subcommand(
            self._command, self._commandline, self._params.copy()
        )

    def run_script(self, script):
        """Run nested commands in a context wrapping this command's context."""
        self._context._check_valid()
        context = GCodeContextScope(
            self._context, self._gcode.get_interrupt_token()
        )
        try:
            self._gcode._process_commands(
                script.split("\n"),
                ack_callback=None,
                context=context,
            )
        finally:
            context.invalidate()

    def without_lock(self) -> ContextManager[None]:
        """Release the shared G-code mutex until the context exits."""
        return self._context.release()

    def run_without_gcode_lock(self, callback, *args, **kwargs):
        """Run a callback while this command's G-code mutex is released."""
        with self.without_lock():
            return callback(*args, **kwargs)

    def get_interrupt_token(self):
        self._context._check_valid()
        return self._context.get_interrupt_token()

    def wait_while(self, condition_cb, error_on_cancel=True, interval=1.0):
        """Wait for a condition or interruption."""
        return self.get_interrupt_token().wait_while(
            condition_cb, error_on_cancel, interval
        )

    def sleep(self, duration, error_on_cancel=True):
        """Sleep until interrupted or the duration elapses."""
        return self.get_interrupt_token().sleep(duration, error_on_cancel)

    def get_command(self):
        return self._command

    def get_commandline(self):
        return self._commandline

    def get_command_parameters(self):
        return self._params

    def get_raw_command_parameters(self):
        command = self._command
        origline = self._commandline
        param_start = len(command)
        param_end = len(origline)
        if origline[:param_start].upper() != command:
            # Skip any gcode line-number and ignore any trailing checksum
            param_start += origline.upper().find(command)
            end = origline.rfind("*")
            if end >= 0 and origline[end + 1 :].isdigit():
                param_end = end
        if origline[param_start : param_start + 1].isspace():
            param_start += 1
        return origline[param_start:param_end]

    def ack(self, msg=None):
        if self._ack_callback is None:
            return False
        return self._ack_callback(msg)

    # Parameter parsing helpers
    class sentinel:
        pass

    def get(
        self,
        name,
        default=sentinel,
        parser=str,
        minval=None,
        maxval=None,
        above=None,
        below=None,
    ):
        if parser is float:
            parser = mathutil.safe_float
        value = self._params.get(name)
        if value is None:
            if default is self.sentinel:
                raise self.error(
                    "Error on '%s': missing %s" % (self._commandline, name)
                )
            return default
        try:
            value = parser(value)
        except:
            raise self.error(
                "Error on '%s': unable to parse %s" % (self._commandline, value)
            )
        if minval is not None and value < minval:
            raise self.error(
                "Error on '%s': %s must have minimum of %s"
                % (self._commandline, name, minval)
            )
        if maxval is not None and value > maxval:
            raise self.error(
                "Error on '%s': %s must have maximum of %s"
                % (self._commandline, name, maxval)
            )
        if above is not None and value <= above:
            raise self.error(
                "Error on '%s': %s must be above %s"
                % (self._commandline, name, above)
            )
        if below is not None and value >= below:
            raise self.error(
                "Error on '%s': %s must be below %s"
                % (self._commandline, name, below)
            )
        return value

    def get_int(self, name, default=sentinel, minval=None, maxval=None):
        return self.get(name, default, parser=int, minval=minval, maxval=maxval)

    def get_float(
        self,
        name,
        default=sentinel,
        minval=None,
        maxval=None,
        above=None,
        below=None,
    ):
        return self.get(
            name,
            default,
            parser=mathutil.safe_float,
            minval=minval,
            maxval=maxval,
            above=above,
            below=below,
        )


# Parse and dispatch G-Code commands
class GCodeDispatch:
    error = CommandError
    Coord = Coord

    def __init__(self, printer):
        self.printer = printer
        self.is_fileinput = not not printer.get_start_args().get("debuginput")
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        printer.register_event_handler(
            "klippy:disconnect", self._handle_disconnect
        )
        # Command handling
        self.is_printer_ready = False
        self.mutex = printer.get_reactor().mutex()
        self.output_callbacks = []
        self.base_gcode_handlers = self.gcode_handlers = {}
        self.ready_gcode_handlers = {}
        self.gcode_lockfree = {}
        self.mux_commands = {}
        self.gcode_help = {}
        self.status_commands = {}
        self._interrupt_token = InterruptToken(
            printer.get_reactor(), printer.is_shutdown
        )
        # Register commands needed before config file is loaded
        handlers = [
            "M110",
            "M112",
            "M115",
            "RESTART",
            "FIRMWARE_RESTART",
            "ECHO",
            "STATUS",
            "HELP",
            "HEATER_INTERRUPT",
            "LOG_ROLLOVER",
        ]
        for cmd in handlers:
            func = getattr(self, "cmd_" + cmd)
            desc = getattr(self, "cmd_" + cmd + "_help", None)
            self.register_command(
                cmd,
                func,
                True,
                desc,
                lockfree=cmd in ("M112", "HEATER_INTERRUPT"),
            )

    def get_interrupt_token(self):
        return self._interrupt_token

    def interrupt(self, error=None):
        token = self._interrupt_token
        self._interrupt_token = InterruptToken(
            self.printer.get_reactor(), self.printer.is_shutdown
        )
        token.interrupt(error)

    def is_traditional_gcode(self, cmd):
        # A "traditional" g-code command is a letter and followed by a number
        try:
            cmd = cmd.upper().split()[0]
            val = float(cmd[1:])
            return cmd[0].isupper() and cmd[1].isdigit()
        except:
            return False

    def register_command(
        self, cmd, func, when_not_ready=False, desc=None, lockfree=False
    ):
        if func is None:
            old_cmd = self.ready_gcode_handlers.get(cmd)
            self.gcode_lockfree.pop(cmd, None)
            if cmd in self.ready_gcode_handlers:
                del self.ready_gcode_handlers[cmd]
            if cmd in self.base_gcode_handlers:
                del self.base_gcode_handlers[cmd]
            self._build_status_commands()
            return old_cmd
        if desc is None and func.__doc__:
            desc = func.__doc__
        if cmd in self.ready_gcode_handlers:
            raise self.printer.config_error(
                "gcode command %s already registered" % (cmd,)
            )
        if not self.is_traditional_gcode(cmd):
            if (
                cmd.upper() != cmd
                or not cmd.replace("_", "A").isalnum()
                or cmd[0].isdigit()
                or cmd[1:2].isdigit()
            ):
                raise self.printer.config_error(
                    "Can't register '%s' as it is an invalid name" % (cmd,)
                )
            origfunc = func

            def func(params):
                return origfunc(self._get_extended_params(params))

        self.ready_gcode_handlers[cmd] = func
        if lockfree:
            self.gcode_lockfree[cmd] = True
        if when_not_ready:
            self.base_gcode_handlers[cmd] = func
        if desc is not None:
            self.gcode_help[cmd] = desc
        self._build_status_commands()

    def register_mux_command(self, cmd, key, value, func, desc=None):
        prev = self.mux_commands.get(cmd)
        if prev is None:

            def handler(gcmd):
                return self._cmd_mux(cmd, gcmd)

            self.register_command(cmd, handler, desc=desc)
            self.mux_commands[cmd] = prev = (key, {})
        prev_key, prev_values = prev
        if prev_key != key:
            raise self.printer.config_error(
                "mux command %s %s %s may have only one key (%s)"
                % (cmd, key, value, prev_key)
            )
        if value in prev_values:
            raise self.printer.config_error(
                "mux command %s %s %s already registered (%s)"
                % (cmd, key, value, prev_values)
            )
        prev_values[value] = func

    def get_command_help(self):
        return dict(self.gcode_help)

    def get_status(self, eventtime):
        return {"commands": self.status_commands}

    def _build_status_commands(self):
        commands = {cmd: {} for cmd in self.gcode_handlers}
        for cmd in self.gcode_help:
            if cmd in commands:
                commands[cmd]["help"] = self.gcode_help[cmd]
        self.status_commands = commands

    def register_output_handler(self, cb):
        self.output_callbacks.append(cb)

    def _handle_shutdown(self):
        self.interrupt(WaitInterruption("Printer is shutdown"))
        if not self.is_printer_ready:
            return
        self.is_printer_ready = False
        self.gcode_handlers = self.base_gcode_handlers
        self._build_status_commands()
        self._respond_state("Shutdown")

    def _handle_disconnect(self):
        self.interrupt()
        self._respond_state("Disconnect")

    def _handle_ready(self):
        self.is_printer_ready = True
        self.gcode_handlers = self.ready_gcode_handlers
        self._build_status_commands()
        self._respond_state("Ready")

    # Parse input into commands
    args_r = re.compile("([A-Z_]+|[A-Z*])")
    # "G1 X10.5 E-.8": a command and numbers only, one space apart
    plain_r = re.compile(r"[A-MO-Z][0-9]+(?: [A-Z][-+]?[0-9.]+)*")

    def _parse_line(self, line):
        # Break line into parts and determine command
        upper = line.upper()
        if self.plain_r.fullmatch(upper):
            # Nearly every line of a print, at half the cost of the code below
            words = upper.split(" ")
            return words[0], {word[0]: word[1:] for word in words}
        parts = self.args_r.split(upper)
        if "".join(parts[:2]) == "N":
            # Skip line number at start of command
            cmd = "".join(parts[3:5]).strip()
        else:
            cmd = "".join(parts[:3]).strip()
        params = {
            parts[i]: parts[i + 1].strip() for i in range(1, len(parts), 2)
        }
        return cmd, params

    def _process_commands(self, commands, ack_callback, context: GCodeContext):
        with context.manage():
            for line in commands:
                # Ignore comments and leading/trailing spaces
                line = origline = line.strip()
                cpos = line.find(";")
                if cpos >= 0:
                    line = line[:cpos]
                cmd, params = self._parse_line(line)
                if cmd == "RETURN" and context.is_nested():
                    return
                try:
                    if (
                        cmd not in self.gcode_lockfree
                        and not context.owns_mutex()
                    ):
                        context.acquire_mutex()
                    scope = GCodeContextScope(
                        context, self.get_interrupt_token()
                    )
                    try:
                        gcmd = GCodeCommand(
                            self, cmd, origline, params, ack_callback, scope
                        )
                        handler = self.gcode_handlers.get(cmd, self.cmd_default)
                        handler(gcmd)
                    finally:
                        scope.invalidate()
                except self.error as e:
                    self._respond_error(str(e))
                    self.printer.send_event("gcode:command_error")
                    raise
                except:
                    msg = 'Internal error on command:"%s"' % (cmd,)
                    logging.exception(msg)
                    self.printer.invoke_shutdown(msg)
                    self._respond_error(msg)
                    raise

    def run_script_from_command(self, script, gcmd=None):
        """Use the command context, or the legacy escape hatch when omitted."""
        if gcmd is not None:
            return gcmd.run_script(script)
        if not self.mutex.test():
            raise self.error(
                "run_script_from_command requires the G-code mutex"
            )
        self._process_commands(
            script.split("\n"),
            ack_callback=None,
            context=GCodeContextLegacy(self.mutex),
        )

    def run_script(self, script):
        self._process_commands(
            script.split("\n"),
            ack_callback=None,
            context=GCodeContextRoot(self.mutex),
        )

    def run_interactive_script(self, script, ack_callback=None):
        """Run until the script returns or first releases its G-code lock."""
        reactor = self.printer.get_reactor()
        handoff = reactor.completion()
        context = GCodeContextInteractive(self.mutex, handoff)

        def run(eventtime):
            error = None
            try:
                self._process_commands(
                    script.split("\n"), ack_callback, context
                )
            except Exception as e:
                error = e
            finally:
                if not handoff.test():
                    handoff.complete(error)

        reactor.register_callback(run)
        result = handoff.wait()
        if isinstance(result, Exception):
            raise result

    def get_mutex(self):
        return self.mutex

    def create_gcode_command(
        self,
        command,
        commandline,
        params,
        *,
        context: GCodeContextScope | None = None,
    ):
        if context is None:
            context = GCodeContextScope(
                GCodeContextLegacy(self.mutex), self.get_interrupt_token()
            )
        return GCodeCommand(
            self,
            command,
            commandline,
            params,
            None,
            context,
        )

    # Response handling
    def respond_raw(self, msg):
        for cb in self.output_callbacks:
            cb(msg)

    def respond_info(self, msg, log=True):
        if log:
            logging.info(msg)
        lines = [l.strip() for l in msg.strip().split("\n")]
        self.respond_raw("// " + "\n// ".join(lines))

    def _respond_error(self, msg):
        logging.warning(msg)
        lines = msg.strip().split("\n")
        if len(lines) > 1:
            self.respond_info("\n".join(lines), log=False)
        self.respond_raw("!! %s" % (lines[0].strip(),))
        if self.is_fileinput:
            self.printer.request_exit("error_exit")

    def _respond_state(self, state):
        self.respond_info("Klipper state: %s" % (state,), log=False)

    # Parameter parsing helpers
    # Printable text without the characters shlex treats specially: " ' \ # ;
    plain_params_r = re.compile(r"[ \t\r\n!$-&(-:<-\[\]-~]*")

    def _get_extended_params(self, gcmd):
        rawparams = gcmd.get_raw_command_parameters()
        if self.plain_params_r.fullmatch(rawparams):
            # Nothing quoted: shlex would only split on the spaces, reading
            # one character at a time
            args = rawparams.split()
        else:
            # Extract args while allowing shell style quoting
            args = shlex.shlex(rawparams, posix=True)
            args.whitespace_split = True
            args.commenters = "#;"
        try:
            eparams = [earg.split("=", 1) for earg in args]
            eparams = {k.upper(): v for k, v in eparams}
        except ValueError as e:
            raise self.error(
                "Malformed command '%s'" % (gcmd.get_commandline(),)
            )
        # Update gcmd with new parameters
        gcmd._params.clear()
        gcmd._params.update(eparams)
        return gcmd

    # G-Code special command handlers
    def cmd_default(self, gcmd):
        cmd = gcmd.get_command()
        if cmd == "M105":
            # Don't warn about temperature requests when not ready
            gcmd.ack("T:0")
            return
        if cmd == "M21":
            # Don't warn about sd card init when not ready
            return
        if not self.is_printer_ready:
            raise gcmd.error(self.printer.get_state_message()[0])
            return
        if not cmd:
            cmdline = gcmd.get_commandline()
            if cmdline:
                logging.debug(cmdline)
            return
        if " " in cmd:
            # Handle M117/M118 gcode with numeric and special characters
            realcmd = cmd.split()[0]
            if realcmd in ["M117", "M118", "M23"]:
                handler = self.gcode_handlers.get(realcmd, None)
                if handler is not None:
                    gcmd._command = realcmd
                    handler(gcmd)
                    return
        elif cmd in ["M140", "M104"] and not gcmd.get_float("S", 0.0):
            # Don't warn about requests to turn off heaters when not present
            return
        elif cmd == "M107" or (
            cmd == "M106"
            and (not gcmd.get_float("S", 1.0) or self.is_fileinput)
        ):
            # Don't warn about requests to turn off fan when fan not present
            return
        gcmd.respond_info('Unknown command:"%s"' % (cmd,))
        self.printer.send_event("gcode:unknown_command", cmd)

    def _cmd_mux(self, command, gcmd):
        key, values = self.mux_commands[command]
        if None in values:
            key_param = gcmd.get(key, None)
        else:
            key_param = gcmd.get(key)
        if key_param not in values:
            raise gcmd.error(
                "The value '%s' is not valid for %s" % (key_param, key)
            )
        values[key_param](gcmd)

    # Low-level G-Code commands that are needed before the config file is loaded
    def cmd_M110(self, gcmd):
        # Set Current Line Number
        pass

    def cmd_M112(self, gcmd):
        # Emergency Stop
        self.printer.invoke_shutdown("Shutdown due to M112 command")

    def cmd_M115(self, gcmd):
        # Get Firmware Version and Capabilities
        software_version = self.printer.get_start_args().get("software_version")
        kw = {"FIRMWARE_NAME": "Kalico", "FIRMWARE_VERSION": software_version}
        msg = " ".join(["%s:%s" % (k, v) for k, v in kw.items()])
        did_ack = gcmd.ack(msg)
        if not did_ack:
            gcmd.respond_info(msg)

    def request_restart(self, result):
        if self.is_printer_ready:
            toolhead = self.printer.lookup_object("toolhead")
            print_time = toolhead.get_last_move_time()
            if result == "exit":
                logging.info("Exiting (print time %.3fs)" % (print_time,))
            self.printer.send_event("gcode:request_restart", print_time)
            toolhead.dwell(0.500)
            toolhead.wait_moves()
        self.printer.request_exit(result)

    cmd_RESTART_help = "Reload config file and restart host software"

    def cmd_RESTART(self, gcmd):
        self.request_restart("restart")

    cmd_FIRMWARE_RESTART_help = "Restart firmware, host, and reload config"

    def cmd_FIRMWARE_RESTART(self, gcmd):
        self.request_restart("firmware_restart")

    def cmd_ECHO(self, gcmd):
        gcmd.respond_info(gcmd.get_commandline(), log=False)

    cmd_STATUS_help = "Report the printer status"

    def cmd_STATUS(self, gcmd):
        if self.is_printer_ready:
            self._respond_state("Ready")
            return
        msg = self.printer.get_state_message()[0]
        msg = msg.rstrip() + "\nKlipper state: Not ready"
        raise gcmd.error(msg)

    cmd_HELP_help = "Report the list of available extended G-Code commands"

    def cmd_HELP(self, gcmd):
        cmdhelp = []
        if not self.is_printer_ready:
            cmdhelp.append("Printer is not ready - not all commands available.")
        cmdhelp.append("Available extended commands:")
        for cmd in sorted(self.gcode_handlers):
            if cmd in self.gcode_help:
                cmdhelp.append("%-10s: %s" % (cmd, self.gcode_help[cmd]))
        gcmd.respond_info("\n".join(cmdhelp), log=False)

    def cmd_HEATER_INTERRUPT(self, gcmd):
        self.interrupt()

    def cmd_LOG_ROLLOVER(self, gcmd):
        self.printer.bglogger.doRollover()


# Support reading gcode from a pseudo-tty interface
class GCodeIO:
    def __init__(self, printer):
        self.printer = printer
        self.gcode = printer.lookup_object("gcode")
        self.gcode_mutex = self.gcode.get_mutex()
        self.fd = printer.get_start_args().get("gcode_fd")
        self.reactor = printer.get_reactor()
        self.is_printer_ready = False
        self.is_processing_data = False
        self.is_fileinput = not not printer.get_start_args().get("debuginput")
        self.pipe_is_active = True
        self.fd_handle = None
        if not self.is_fileinput:
            self.gcode.register_output_handler(self._respond_raw)
            self.fd_handle = self.reactor.register_fd(
                self.fd, self._process_data
            )
        self.partial_input = ""
        self.pending_commands = []
        self.bytes_read = 0
        self.input_log = collections.deque([], 50)
        # Register event handlers
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        printer.register_event_handler(
            "klippy:analyze_shutdown", self._handle_analyze_shutdown
        )

    def _handle_ready(self):
        self.is_printer_ready = True
        if self.is_fileinput and self.fd_handle is None:
            self.fd_handle = self.reactor.register_fd(
                self.fd, self._process_data
            )

    def _handle_analyze_shutdown(self, msg, details):
        out = []
        out.append("Dumping gcode input %d blocks" % (len(self.input_log),))
        for eventtime, data in self.input_log:
            out.append("Read %f: %s" % (eventtime, repr(data)))
        logging.info("\n".join(out))

    def _handle_shutdown(self):
        if not self.is_printer_ready:
            return
        self.is_printer_ready = False
        if self.is_fileinput:
            self.printer.request_exit("error_exit")

    m112_r = re.compile(r"^(?:[nN][0-9]+)?\s*[mM]112(?:\s|$)")

    def _process_data(self, eventtime):
        # Read input, separate by newline, and add to pending_commands
        try:
            data = str(os.read(self.fd, 4096).decode())
        except (os.error, UnicodeDecodeError):
            logging.exception("Read g-code")
            return
        self.input_log.append((eventtime, data))
        self.bytes_read += len(data)
        lines = data.split("\n")
        lines[0] = self.partial_input + lines[0]
        self.partial_input = lines.pop()
        pending_commands = self.pending_commands
        pending_commands.extend(lines)
        self.pipe_is_active = True
        # Special handling for debug file input EOF
        if not data and self.is_fileinput:
            if not self.is_processing_data:
                self.reactor.unregister_fd(self.fd_handle)
                self.fd_handle = None
                self.gcode.request_restart("exit")
            pending_commands.append("")
        # Handle case where multiple commands pending
        if len(pending_commands) < 20:
            # Check for M112 out-of-order
            for line in lines:
                if self.m112_r.match(line) is not None:
                    self.gcode.cmd_M112(None)
        if self.is_processing_data:
            if len(pending_commands) >= 20:
                # Stop reading input
                self.reactor.unregister_fd(self.fd_handle)
                self.fd_handle = None
            return
        # Process commands
        self.is_processing_data = True
        while pending_commands:
            self.pending_commands = []
            for line in pending_commands:
                self._process_command(line)
            pending_commands = self.pending_commands
        self.is_processing_data = False
        if self.fd_handle is None:
            self.fd_handle = self.reactor.register_fd(
                self.fd, self._process_data
            )

    def _process_command(self, line):
        acknowledged = False

        def ack(msg=None):
            nonlocal acknowledged
            if acknowledged:
                return False
            acknowledged = True
            self.gcode.respond_raw("ok" if not msg else "ok %s" % (msg,))
            return True

        try:
            if self.is_fileinput:
                self.gcode._process_commands(
                    [line], ack, GCodeContextRoot(self.gcode_mutex)
                )
            else:
                self.gcode.run_interactive_script(line, ack)
        except Exception:
            # Dispatch has already reported the error (and shut down on bugs).
            pass
        finally:
            ack()

    def _respond_raw(self, msg):
        if self.pipe_is_active:
            try:
                os.write(self.fd, (msg + "\n").encode())
            except os.error:
                logging.exception("Write g-code response")
                self.pipe_is_active = False

    def stats(self, eventtime):
        return False, "gcodein=%d" % (self.bytes_read,)


def add_early_printer_objects(printer):
    printer.add_object("gcode", GCodeDispatch(printer))
    printer.add_object("gcode_io", GCodeIO(printer))
