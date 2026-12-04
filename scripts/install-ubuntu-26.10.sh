#!/bin/bash
# This script installs Kalico on an Ubuntu 26.10 ("Stonking Stingray") machine
#
# This release ships no newlib for ARM; the toolchain uses picolibc, and the
# build links with -lc when libc_nano is absent (see check-libc-nano in the
# top-level Makefile).

PYTHONDIR="${HOME}/klippy-env"
SYSTEMDDIR="/etc/systemd/system"
KLIPPER_USER=$USER

# Step 1: Install system packages
install_packages()
{
    # Packages for python cffi
    PKGLIST="build-essential python3 python3-dev python3-virtualenv libffi-dev"
    # kconfig requirements
    PKGLIST="${PKGLIST} libncurses-dev"
    # source control and building
    PKGLIST="${PKGLIST} git make pkg-config"
    # libusb 0.1, needed to build hub-ctrl
    PKGLIST="${PKGLIST} libusb-dev"
    # USB flashing tools (hid-flash builds with pkg-config libusb-1.0)
    PKGLIST="${PKGLIST} libusb-1.0-0-dev"
    # ARM chip installation and building
    PKGLIST="${PKGLIST} stm32flash dfu-util"
    PKGLIST="${PKGLIST} gcc-arm-none-eabi binutils-arm-none-eabi picolibc-arm-none-eabi"
    # C++ standard headers for the ARM toolchain (needed by src/indx)
    PKGLIST="${PKGLIST} libstdc++-arm-none-eabi"

    # Update system package info
    report_status "Running apt-get update..."
    sudo apt-get update

    # Install desired packages
    report_status "Installing packages..."
    sudo apt-get install --yes ${PKGLIST}
}

# Step 2: Create python virtual environment
create_virtualenv()
{
    report_status "Updating python virtual environment..."

    # Create virtualenv if it doesn't already exist
    [ ! -d ${PYTHONDIR} ] && virtualenv -p python3 ${PYTHONDIR}

    # Install/update dependencies
    ${PYTHONDIR}/bin/pip install -r ${SRCDIR}/scripts/klippy-requirements.txt
}

# Step 3: Install startup script
install_script()
{
    # Uses the moonraker printer_data layout
    KLIPPER_DATA="${HOME}/printer_data"
    report_status "Installing system start script..."
    mkdir -p ${KLIPPER_DATA}/config ${KLIPPER_DATA}/comms ${KLIPPER_DATA}/logs
    sudo /bin/sh -c "cat > $SYSTEMDDIR/klipper.service" << EOF
#Systemd service file for klipper
[Unit]
Description=Starts klipper on startup
After=network.target

[Install]
WantedBy=multi-user.target

[Service]
Type=simple
User=$KLIPPER_USER
RemainAfterExit=yes
WorkingDirectory=${SRCDIR}
ExecStart=${PYTHONDIR}/bin/python ${SRCDIR}/klippy/klippy.py ${KLIPPER_DATA}/config/printer.cfg -I ${KLIPPER_DATA}/comms/klippy.serial -a ${KLIPPER_DATA}/comms/klippy.sock -l ${KLIPPER_DATA}/logs/klippy.log
Restart=always
RestartSec=10
EOF
# Use systemctl to enable the klipper systemd service script
    sudo systemctl enable klipper.service
}

# Step 4: Start host software
start_software()
{
    report_status "Launching Klipper host software..."
    sudo systemctl start klipper
}

# Helper functions
report_status()
{
    echo -e "\n\n###### $1"
}

verify_ready()
{
    if [ "$EUID" -eq 0 ]; then
        echo "This script must not run as root"
        exit -1
    fi
}

# Force script to exit if an error occurs
set -e

# Find SRCDIR from the pathname of this script
SRCDIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )"/.. && pwd )"

# Run installation steps defined above
verify_ready
install_packages
create_virtualenv
install_script
start_software
