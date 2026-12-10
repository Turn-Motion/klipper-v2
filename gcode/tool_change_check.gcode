; ---------------------------------------------------------------------------
; tool_change_check.gcode
;
; Drives real tool changes through [tool_changer] against the real
; [dual_carriage] module, the real rails and the real safety checks.
; test/test_tool_changer.py checks the arithmetic and the ordering
; against fakes; this file checks that the same thing works when the
; carriages, the limits and the kinematics are the genuine ones.
;
; Three things here cannot be checked without a whole machine:
;
;   * switching to T1 changes the X travel limits to the dual
;     carriage's, so a move legal for one carriage and not the other
;     has to be judged against the carriage that is actually active;
;   * a G28 in the middle of the file must leave T1's carriage active,
;     not the one that homed last;
;   * the bed is at the far end of its travel straight after homing, so
;     the clearance lift has no headroom and has to be skipped rather
;     than driving a bed motor into its limit.
;
; Axes: X Y (gantry)  Z A B (vertical bed actuators)
; ---------------------------------------------------------------------------

G28                      ; bed first (coordinated, then individually), then XY
G90
M83

TOOL_LIST                ; the roster, into the output file

; --- T0 is the tool the machine boots into -------------------------------
G1 Z50 A50 B50 F300      ; bed clear of the nozzle
G1 X200 Y150 F3000

; --- change to T1 --------------------------------------------------------
; Parks carriage x at -32.0, then makes dual_carriage the X axis.  The
; offset moves by T1 minus T0, which is Y-6 and Z/A/B+0.4.
T1
G1 X300 Y150 F3000       ; legal for dual_carriage (50..655)
G1 X600 Y150 F3000       ; legal ONLY for dual_carriage - x stops at 570
G1 Z45 A45 B45 F300

; --- home in the middle of the file --------------------------------------
; Homing activates the carriage it homed last.  T1 has to come back
; without being asked, or the rest of the file prints with T0's nozzle
; at T1's offsets.
G28
G1 X300 Y150 F3000       ; still the dual carriage's range
G1 Z50 A50 B50 F300

; --- selecting T1 again must change nothing ------------------------------
T1

; --- and back to T0 ------------------------------------------------------
T0
G1 X100 Y150 F3000
G1 X560 Y150 F3000       ; legal for x (-32.5..570)

; --- leave the bed clear --------------------------------------------------
G1 Z200 A200 B200 F300
M400
