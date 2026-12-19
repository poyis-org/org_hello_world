import asyncio
from mavsdk_grpc import System
from mavsdk_grpc.param import ParamError


async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    # 讀：型別要選對
    vel = await drone.param.get_param_float("MPC_XY_VEL_MAX")
    dll = await drone.param.get_param_int("NAV_DLL_ACT")
    print("MPC_XY_VEL_MAX =", vel, "| NAV_DLL_ACT =", dll)

    # 寫：MAVSDK 會等飛控唸回來，對不上就丟 ParamError
    try:
        await drone.param.set_param_float("MPC_XY_VEL_MAX", 8.0)
        print("改完：", await drone.param.get_param_float("MPC_XY_VEL_MAX"))
    except ParamError as e:
        print("寫入失敗：", e._result.result)
    finally:
        await drone.param.set_param_float("MPC_XY_VEL_MAX", vel)

    # 下載全部
    all_params = await drone.param.get_all_params()
    print("整數參數", len(all_params.int_params), "個，小數參數",
          len(all_params.float_params), "個")


asyncio.run(main())
