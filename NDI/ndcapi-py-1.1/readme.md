# Python CAPI Sample

This directory contains a Python combined API sample for Polaris and Aurora.

`ndcapipy` contains the following modules:

- **ndtypes** - common data types used by `ndcapipy`
- **datafile** - reading and writing NDI data files in CSV format
- **comm** - basic communication with NDI devices
- **capi** - implementation of Combined API for Polaris and Aurora
- **ndtracker** - common interface to NDI devices. Includes implementation of
  - Aurora v3
  - Vega/Lyra
  - Spectra/Vicra

## How to use:
The Python sample is created with a Visual Studio solution file. It was developed Anaconda for Python 3.1 on Windows, but experienced Python developers will know how to deploy a working Python development environment.

*Note*: you may use Visual Studio Code if you do not have an enterprise version of Visual Studio.

## Windows: 

### Install the Conda Package Manager 

1. If you already have Python installed on your computer, you will need to uninstall it before beginning the Conda installation process.
1. Download the Windows version of the Miniconda3 installer wizard here: https://docs.conda.io/projects/miniconda/en/latest/
1. Run the Conda installation wizard you downloaded in the previous step.
   1. Follow the wizard instructions until you reach the step to "Customize how Miniconda3 integrates with Windows".
   1. In the "Advanced Installation Options", check the "Add Minconda3 to my PATH environment variable".

### Setting up Visual Studio with Python Support
Use the Visual Studio installer to ensure you have Python 3 support in your Visual Studio installation.

If you are using Visual Studio code, follow these instructions:
1. Open Visual Studio, and launch the "VS Code marketplace".
1. Search for Python.
1. Choose the "Python" extension, and install it.

### Opening ndcapipy in Visual Studio
1. Start Visual Studio.
1. Import the CAPISample.sln solution file.
1. Ensure Visual Studio finds the source files as well as the Python 3 that is on the %PATH%.
![Screen capture of Visual Studio solution](docs\vs_solution.png "Screen capture of Visual Studio solution")

### Serial port support in Visual Studio 
1. In the Visual Studio solution, select the Python 3.x Environment and use the "Manage packages..."
![Visual Studio link to manage Python Packages](docs/vs_python_pkg_management.png "Visual Studio link to manage Python Packages")
1. Ensure that the "`pyserial`" package is installed.

The included environment.yml file specifies the same.

## Linux & macOS:

In a new terminal window:

1. Run the appropriate miniconda3 silent install for your OS:

### Linux:
*Note*: On some distributions, you will have to first install `wget` using your native package manager.
```
mkdir -p ~/miniconda3
wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -O ~/miniconda3/miniconda.sh
bash ~/miniconda3/miniconda.sh -b -u -p ~/miniconda3
rm ~/miniconda3/miniconda.sh
```

### macOS:

#### Intel:
```
mkdir -p ~/miniconda3
curl https://repo.anaconda.com/miniconda/Miniconda3-latest-MacOSX-x86_64.sh -o ~/miniconda3/miniconda.sh
bash ~/miniconda3/miniconda.sh -b -u -p ~/miniconda3
rm ~/miniconda3/miniconda.sh
``` 

#### Apple Silicon:
```
mkdir -p ~/miniconda3
curl https://repo.anaconda.com/miniconda/Miniconda3-latest-MacOSX-arm64.sh -o ~/miniconda3/miniconda.sh
bash ~/miniconda3/miniconda.sh -b -u -p ~/miniconda3
rm ~/miniconda3/miniconda.sh
```

then regardless of OS, you must refresh your terminal or run:
```
source ~/miniconda3/bin/activate
```
For more information, visit: https://www.anaconda.com/docs/getting-started/miniconda/install

4. Run the conda package manager commands individually to install the dependencies: `conda install numpy`, `conda install pyserial`.

## General Usage:

### Overriding wired tool with missing or corrupt SROM
1. Create a .ini file for the corresponding device in the root directory (e.g. NDAurora.ini)
1. Specify header as `[WiredTool_Port_0#]` where # corresponds to the physical port on the device the tool is plugged into
1. Under the header, specify srom=`Path to .rom file`

#### Example: NDAurora.ini
```
[WiredTool_Port_03]
srom="C:\Temp\roms\10001641-01.rom"
```
This overrides the SROM of the tool physically plugged into port 3 with the one specified in the path only if the existing SROM is missing or corrupt.

### Running the sample
If you are using the Visual Studio solution, edit the properties of the ndcapipy project. Use the "Script arguments" section to set the command-line arguments for the script.
![Screen capture of sample command-line arguments](docs\vs_debug_cmdline.png "Screen capture of sample command-line arguments")

Run the script to see how the sample connects to the specified system.

Otherwise, you will need to run the script manually from the terminal (e.g., `python3 sample.py [ARGS]`).
Make sure you are in the same directory as the sample.py file if you are going to be running it manually.

Learn how the command-line arguments work by opening the sample.py source file:
```
sample.py <connection> [-l|--load <Polaris wireless tool SROM file path>] [-t|--time <Length of time to track>] [-p|--port <Port to connect to on socket>]
```
### Connections
First connect the NDI measurement system to the host machine and ensure the device is visible on the OS.

#### For ethernet devices, ensure the host machine can ping the hostname or IP address of the NDI device:
The connection argument to connect to an ethernet device is the device's hostname, the serial-number (S/N) (e.g. P9-1234). 

#### For serial devices, ensure that the operating system recognizes the serial port:
- On Windows this will be a COM port listed in the device manager. (e.g. COM7, you will also need to verify that the USB drivers are installed)
- On Linux this will be a /dev/tty* device. (usually /dev/ttyUSB# (e.g. /dev/ttyUSB0))
- On MacOS this will be /dev/cu.usbserial-xxxxx and /dev/tty.usbserial-xxxxx. Use the /dev/cu.usbserial-xxxxx port as it is the variant that supports blocked reads and writes. (e.g. /dev/cu.USBSerial-140)

#### Example for a Polaris Vega (ethernet):
```
python3 sample.py P9-1234 -l /home/username/roms/8700340.rom -t1
```

#### Example for a Aurora (serial):
```
python3 sample.py /dev/ttyUSB0 -t1
```