#!/usr/bin/env python3
"""
Smoke test: is ArduPilot SITL reachable by MAVSDK on the port mission_node will use?

  python3 tools/mavsdk_check.py                      # default udpin://0.0.0.0:14540
  python3 tools/mavsdk_check.py udp://:14540         # older MAVSDK syntax
  python3 tools/mavsdk_check.py --fly                # also arm, takeoff 3 m, land
"""
import asyncio
import sys
from mavsdk import System


async def main(addr, fly):
    d = System()
    print('connecting', addr)
    await d.connect(system_address=addr)
    async for s in d.core.connection_state():
        if s.is_connected:
            print('CONNECTED')
            break
    async for h in d.telemetry.health():
        print(f'global_pos_ok={h.is_global_position_ok} home_ok={h.is_home_position_ok}')
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    async for p in d.telemetry.position():
        print(f'pos {p.latitude_deg:.7f}, {p.longitude_deg:.7f}  rel_alt {p.relative_altitude_m:.2f}')
        break
    async for m in d.telemetry.flight_mode():
        print('mode', m)
        break
    if fly:
        await d.action.set_takeoff_altitude(3.0)
        await d.action.arm()
        await d.action.takeoff()
        await asyncio.sleep(10)
        await d.action.land()
        async for a in d.telemetry.in_air():
            if not a:
                break
        print('landed OK')


if __name__ == '__main__':
    args = [x for x in sys.argv[1:] if not x.startswith('--')]
    asyncio.run(main(args[0] if args else 'udpin://0.0.0.0:14540', '--fly' in sys.argv))
