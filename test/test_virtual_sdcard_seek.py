from klippy.extras.virtual_sdcard import VirtualSDGCodeProvider


class Reactor:
    NOW = 0.0

    def pause(self, waketime):
        pass


def make_sd(path):
    sd = VirtualSDGCodeProvider.__new__(VirtualSDGCodeProvider)
    sd.reactor = Reactor()
    sd.current_file = open(path, newline="")
    sd.file_position = sd.next_file_position = 0
    return sd


def test_seek_before_the_print_starts(tmp_path):
    gcode = tmp_path / "print.gcode"
    gcode.write_text("G28\nG1 X1\nG1 X2\nG1 X3\n")
    sd = make_sd(gcode)
    sd.set_file_position(10)
    assert sd.file_position == 10
    assert next(sd.get_gcode()) == "G1 X2"


def test_seek_from_a_running_print(tmp_path):
    gcode = tmp_path / "print.gcode"
    gcode.write_text("G28\nG1 X1\nG1 X2\nG1 X3\n")
    sd = make_sd(gcode)
    lines = sd.get_gcode()
    assert next(lines) == "G28"
    sd.set_file_position(16)
    assert next(lines) == "G1 X3"
