# Yamaha V99x8 Tester for MSX
Simple Arduino sketch & PCB to test if a V9958 is real.<br>

- 3/Jul/2026: PCB is designed & Arduino sketch generated (by Claude) but nothing is tested or sanity checked yet (3/Jul/2026).
- 31/Jul/2026: Test PCBs have been fabbed and should be arriving next week.
- 31/Dec/2026: Finally built a PCB to test ... now where was my V9958?!?
- 1/Jan/2027: some minor, but important, PCB changes are required -> Rev. B (not yet done)

Idea is to query the "identification number" of the chip from bits 1-5 of status register S#1:
- 0 = V9938
- 1 = V9948
- 2 = V9958
- 3 = V9968
- 4 = V9978

![Theory of operation 1](/Images/V9958_Tester_Slide_1_Chip_ID_4K.png)

![Theory of operation 2](/Images/V9958_Tester_Slide_2_Three_Checks_4K.png)

![3D of PCB](/Images/Yamaha_VDP_Tester_3D.png)

