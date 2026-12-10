; Three tools on two gantries.  Proves, in a real klippy process, that a
; tool with a carriage on X AND a carriage on Y is selected on both axes,
; that the gantry the incoming tool rides on is not parked, and that a
; G28 mid-file puts both of the active tool's carriages back.
G28
TOOL_LIST
T0
G1 X100 Y50 F6000
T1
; Only legal for the second X carriage of gantry 1
G1 X600 F6000
T2
; Only legal on gantry 2: its own X, and a Y past gantry 1's travel
G1 X500 Y270 F6000
; Homing mid-file leaves the first carriage of each axis active; the
; active tool must be put back on BOTH of its axes
G28
G1 X500 Y270 F6000
T0
; Back on gantry 1: an X only its carriage can reach, and a Y below
; gantry 2's park
G1 X560 Y0 F6000
