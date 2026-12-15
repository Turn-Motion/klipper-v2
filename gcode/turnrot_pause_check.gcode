; Pause, resume and jog through config/turn-client-macros.cfg, on the
; six-axis machine.  Every check is a GET_POSITION, and the verification
; reads the "toolhead:" lines in order, so the numbering below is the
; contract - do not add or remove a GET_POSITION without updating
; sim/verify-axes.sh.
;
;   1  homed
;   2  at the print position, with the bed deliberately NOT level
;   3  paused
;   4  resumed
;   5  after an absolute jog on X, Y and R
;   6  after a relative jog on the three bed axes
;   7  bed moved to 2.0 mm from Z's maximum
;   8  after asking for 50 mm of clearance that is not there
;   9  bed brought back in
;  10  cancelled
;  11  bed taken to an absolute height with its tilt intact

G28
GET_POSITION                       ; 1

G90
; E is deliberately a long way from zero, and Klipper's default is
; ABSOLUTE extrusion (gcode_move turns allow_absolute_extrude on at
; startup).  A retract written as a bare "G1 E-1" would therefore travel
; to E=-1, which from here is 501 mm of filament.  The client macros have
; to put M83 on first, so the retract comes out as exactly 1 mm.
G92 E500
G1 X200 Y100 F6000
; A tilted bed: the three motors differ by 0.2 and 1.0 mm.  That
; difference IS the tilt, so every bed move from here has to carry it
; through unchanged.
G1 Z300 A300.2 B301 F1200
GET_POSITION                       ; 2

PAUSE
GET_POSITION                       ; 3

RESUME
GET_POSITION                       ; 4

; The jog macro has to pass R.  The stock one knows X, Y, Z and E only,
; so on this machine its R button moves nothing.
_CLIENT_LINEAR_MOVE ABSOLUTE=1 X=120 Y=20 R=30
GET_POSITION                       ; 5

; ...and A and B, relative.
_CLIENT_LINEAR_MOVE Z=-3 A=-3 B=-3
GET_POSITION                       ; 6

; Z within 2 mm of its maximum, the other two nowhere near theirs.
G1 Z436.8 A300 B300 F1200
GET_POSITION                       ; 7

; 50 mm asked for, 2.0 mm available on Z and nothing else in the way.
; All three still have to move by the same 2.0, or the bed tilts.
_TURN_BED_CLEARANCE DISTANCE=50
GET_POSITION                       ; 8

G1 Z300 A300 B300 F1200
GET_POSITION                       ; 9

; A cancel on a print that was never paused still backs the bed off
; before it parks.
CANCEL_PRINT
GET_POSITION                       ; 10

; _TURN_BED_TO puts the FIRST bed axis where it is asked and carries the
; others by the same delta.  The bed is at 305/305/305 here (the cancel
; flattened nothing - it moved all three by 5 from 300/300/300), so put
; a tilt back first and check it survives the move.
G1 Z305 A305.4 B306.2 F1200
_TURN_BED_TO HEIGHT=200
GET_POSITION                       ; 11
