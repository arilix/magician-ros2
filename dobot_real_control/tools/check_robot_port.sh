#!/bin/bash
# Where is the Dobot, and who holds a USB serial port? PRINTS ONLY, it does not stop or change anything.
# Use it when the bringup does not work: after a USB glitch the robot comes back as /dev/ttyUSB1 while the old stack still
# holds the vanished /dev/ttyUSB0 ("(deleted)" below). Stop that stack (Ctrl+C in its terminal), then start it again.
echo "== USB serial devices now"
ls -l /dev/ttyUSB* 2>/dev/null || echo "none (is the robot plugged in and switched on?)"
lsusb 2>/dev/null | grep -i -E "10c4:ea60|cp210|silicon labs" || true
echo
echo "== port the driver will use (DOBOT_PORT, else /dev/ttyUSB0, else the only ttyUSB)"
python3 -c "from dobot_driver.port import resolve_port; print(resolve_port())" 2>/dev/null \
  || echo "(source install/setup.bash first)"
echo
echo "== processes holding a ttyUSB port (yours only)"
found=0
for p in $(ps -eo pid= -u "$USER"); do
  for fd in /proc/$p/fd/*; do
    target=$(readlink "$fd" 2>/dev/null) || continue
    case "$target" in
      /dev/ttyUSB*)
        found=1
        printf '%s  %s  -> %s\n' "$p" "$(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-90)" "$target"
        ;;
    esac
  done
done
[ $found = 0 ] && echo "none"
echo
echo "== recent USB events of the kernel"
(journalctl -k --no-pager --since "-30 min" 2>/dev/null || dmesg 2>/dev/null) | grep -i -E "ttyUSB|cp210x|USB disconnect" | tail -6 | cut -c1-140
exit 0
