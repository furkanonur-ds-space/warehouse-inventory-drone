"""
Check that a stalled event loop is reported, with where the main thread was.

No simulator, no flight. The loop is stalled on purpose by sleeping in it.
"""
import asyncio
import contextlib
import io
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scanner as s


def stall_here():
    time.sleep(0.8)          # blocks the loop, as the flights' stall did


async def main():
    asyncio.create_task(s.tick_loop())
    threading.Thread(target=s.watch_loop, args=(threading.get_ident(),),
                     daemon=True).start()
    await asyncio.sleep(0.3)
    calm = s.loop_tick["stalls"]
    stall_here()
    await asyncio.sleep(0.3)
    stalls = s.loop_tick["stalls"]
    s.loop_tick["on"] = False          # the scan is over
    await asyncio.sleep(0.2)
    stall_here()
    await asyncio.sleep(0.3)
    return calm, stalls, s.loop_tick["stalls"]


out = io.StringIO()
with contextlib.redirect_stdout(out):
    calm, after, closed = asyncio.run(main())
text = out.getvalue()
ok = (calm == 0 and after == 1 and "stall_here" in text
      and closed == after)
print("  quiet loop reports nothing      ", "ok" if calm == 0 else "FAILED")
print("  one stall reported once         ", "ok" if after == 1 else f"FAILED ({after})")
print("  report names the blocking call  ", "ok" if "stall_here" in text else "FAILED")
print("  nothing after the scan is over  ", "ok" if closed == after else f"FAILED ({closed})")
print("all checks passed" if ok else "FAILED")
sys.exit(0 if ok else 1)
