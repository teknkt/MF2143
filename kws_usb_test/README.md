# Coral to XRP USB message test

This temporary Windows relay checks delivery only. The XRP test does not import
XRPLib or command motors or the servo. It does not modify the line follower,
`main.py`, the Coral firmware, or the model. The robot must stay connected to
the PC with two USB data cables. Remove any directly connected GPIO wires.

1. In Thonny or your usual MicroPython editor, connect to the XRP and run
   `xrp_receive_test.py` on the robot as a temporary program, without saving it
   as `main.py`. It should print `XRP_TEST_READY`. Close/disconnect the editor's
   serial connection afterwards, without stopping the running program. Some
   editors stop/reset the program on disconnect; if that happens the ping below
   will fail and another method of starting the temporary program is needed.
2. Both devices must be owned by Windows. If the Coral is attached to WSL,
   in Windows PowerShell run `usbipd list`, note the Coral's current BUSID, and
   run `usbipd detach --busid <BUSID>`. Do not detach while flashing. The COM
   number can change. Run `usbipd list` again to find the connected ports.
3. Close serial monitors on both ports. In PowerShell, go to this folder and run:

   ```powershell
   .\windows_bridge.ps1 -CoralPort COM8 -XrpPort COM6
   ```

   Replace COM8 and COM6 with the current values. COM6 was a candidate XRP
   port, not confirmed; unplug/replug the XRP and compare `usbipd list` if
   needed. If PowerShell blocks scripts, run instead:

   ```powershell
   powershell -ExecutionPolicy Bypass -File .\windows_bridge.ps1 -CoralPort COM8 -XrpPort COM6
   ```

4. Wait for `XRP test receiver connected.` Say a word and look for
   `CONFIRMED: XRP received left` (or the word spoken). `Sent` alone is not
   confirmation. `unknown` is displayed but not forwarded. `down` is sent as
   text for this motor-free test only; it does not operate the arm.
5. Press Ctrl+C to stop the bridge. If needed, stop the XRP test or reset the
   XRP; make sure its existing startup program is safe before resetting.

The bridge expects the existing Coral output format `Prediction: left,
confidence: 0.9000`. If the current firmware prints something different, the
bridge will need adapting. Repeated predictions from overlapping windows may
produce multiple acknowledgements: this test deliberately does not debounce
and must not be used to drive motors. COM port ownership and serial behavior
are hardware-dependent; this test has not yet been verified on the devices.
