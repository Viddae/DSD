# DSD
To compile in VS Code: arduino-cli compile --fqbn arduino:avr:uno projectFolder (while inside the main folder DSD/)
To upload on the board: arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno projectFolder
To move into the python environment: source venv/bin/activate (this is needed for the logger)
Start logger: python logger.py

For device connection on windows (to then use WSL): 
1. Install: winget install --interactive --exact dorssel.usbipd-win
2. Check the devices connected: usbipd list
3. Bind device: usbipd bind --busid 'busid'
4. Attach device: usbipd attach --wsl --busid 'busid'
5. Verify inside WSL: lsusb
6. Detach: usbipd detach --busid 'busid'