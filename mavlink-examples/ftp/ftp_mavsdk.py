import asyncio
from mavsdk_grpc import System
from mavsdk_grpc.ftp import FilesystemEntry, FtpError


async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    root = "/fs/microsd/log"          # SITL 改成 "log"
    # list_directory() 回傳 entries：每一項有 name、entry_type、size_bytes（mavsdk-grpc 4.5.0 實測）
    listing = await drone.ftp.list_directory(root)
    DIR = FilesystemEntry.EntryType.DIRECTORY
    day = sorted(e.name for e in listing.entries if e.entry_type == DIR)[-1]
    files = await drone.ftp.list_directory(f"{root}/{day}")
    name = sorted(e.name for e in files.entries if e.name.endswith(".ulg"))[-1]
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
