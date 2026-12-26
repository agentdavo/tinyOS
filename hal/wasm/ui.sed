# SPDX-License-Identifier: MIT OR Apache-2.0
# The panel of the browser machine: its table tilts about X, so the axis that
# devices/embedded_ui.tsv calls B is A here. Only the text the operator reads.
:again
s/\(	text=[^	]*\)\bB\b/\1A/
t again
s/cradle about Y;/cradle about X;/
s/(-90\.\.+90 deg)/(-110..+30 deg)/
