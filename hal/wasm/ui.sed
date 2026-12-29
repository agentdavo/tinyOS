# SPDX-License-Identifier: MIT OR Apache-2.0
# The panel of the browser machine: its table tilts about X, so the axis that
# devices/embedded_ui.tsv calls B is A here. Only the text the operator reads.
:again
s/\(	text=[^	]*\)\bB\b/\1A/
t again
s/cradle about Y;/cradle about X;/
s/(-90\.\.+90 deg)/(-110..+30 deg)/
s|M81   M82   M83    /    HARDWARE CHECK|M81   M82   M83    /    SIM ONLY|
s|CHECK SETUP   /   WRITE HOBRUN\.NGC|WRITE HOB.NGC   /   SIMULATION ONLY|
s|PRESTAGED T18   /   M81 + M82   /   M83 END|M85 P1   /   M18 RELEASE   /   M81 + M82   /   M83 END|
s|VERIFY G54 MID-PLANE   /   QUALIFIED SETUP REQUIRED|VIRTUAL FIXTURE   /   ARBOR AND HEAD CLEARANCE UNVERIFIED|
