import asyncio
from mavsdk_grpc import System
from mavsdk_grpc.ftp import FtpError


async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    root = "/fs/microsd/log"
    listing = await drone.ftp.list_directory(root)
    day = sorted(listing.dirs)[-1]
    files = await drone.ftp.list_directory(f"{root}/{day}")
    name = sorted(f for f in files.files if f.endswith(".ulg"))[-1]
    remote = f"{root}/{day}/{name}"

    try:
        async for p in drone.ftp.download(remote, ".", use_burst=True):
            print(f"  {p.bytes_transferred}/{p.total_bytes}")
    except FtpError as e:
        print("下載失敗：", e._result.result)
        return

    same = await drone.ftp.are_files_identical(name, remote)
    print("CRC 一致" if same else "CRC 不同")


asyncio.run(main())
