#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
px4_build="${PX4_SITL_BUILD:-$workspace/../PX4-Autopilot/build/px4_sitl_default}"
runtime="$workspace/build/px4_sih"

if [[ ! -x "$px4_build/bin/px4" || ! -f "$px4_build/etc/init.d-posix/rcS" ]]; then
  printf 'PX4 SITL 的 bin/px4 或启动目录不存在。请先编译 px4_sitl_default，或设置 PX4_SITL_BUILD。\n' >&2
  exit 1
fi
px4_build="$(cd -- "$px4_build" && pwd)"
mkdir -p -- "$runtime"
exec 9>"$runtime/run.lock"
if ! flock -n 9; then
  printf '这个 PX4 SITL 实例已经启动。\n' >&2
  exit 1
fi

# PX4 的 MAVLink 参数指定目标地址。将进程监听的 IPv4 通配地址也限制为回环地址。
loopback_library="$runtime/px4-loopback.so"
cc -D_GNU_SOURCE -shared -fPIC -Wall -Wextra -O2 -x c - -o "$loopback_library" -ldl <<'C'
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <netinet/in.h>
#include <sys/socket.h>

int bind(int socket, const struct sockaddr *address, socklen_t length)
{
    int (*system_bind)(int, const struct sockaddr *, socklen_t) = dlsym(RTLD_NEXT, "bind");
    if (!system_bind) {
        errno = ENOSYS;
        return -1;
    }

    if (address && length == sizeof(struct sockaddr_in) && address->sa_family == AF_INET) {
        struct sockaddr_in local = *(const struct sockaddr_in *)address;
        if (local.sin_addr.s_addr == htonl(INADDR_ANY)) {
            local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            return system_bind(socket, (const struct sockaddr *)&local, sizeof(local));
        }
    }

    return system_bind(socket, address, length);
}
C

cat > "$runtime/drone6d-startup.sh" <<'SH'
#!/bin/sh
. etc/init.d-posix/rcS
px4-mavlink stream -u 19450 -s HIL_STATE_QUATERNION -r 50
px4-mavlink stream -u 14580 -s EXTENDED_SYS_STATE -r 5
px4-mavlink stream -u 14580 -s HIGHRES_IMU -r 50
SH

unset replay_mode PX4_SIM_SPEED_FACTOR
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-59}"
export PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim PX4_SYS_AUTOSTART=10040
export PX4_PARAM_SENS_EN_GPSSIM=1 PX4_PARAM_COM_ARM_WO_GPS=1
case "${PX4_SIH_VISION_SOURCE:-sih}" in
  sih|topic)
    export PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_BARO_CTRL=0 PX4_PARAM_EKF2_HGT_REF=3
    export PX4_PARAM_EKF2_EV_CTRL=11 PX4_PARAM_EKF2_MAG_TYPE=5
    export PX4_PARAM_EKF2_EVP_NOISE=0.05 PX4_PARAM_EKF2_EV_NOISE_MD=1
    if [[ "${PX4_SIH_VISION_SOURCE:-sih}" == sih ]]; then
      export PX4_PARAM_EKF2_EV_CTRL=15 PX4_PARAM_EKF2_EVV_NOISE=0.06
    fi
    ;;
  disabled)
    export PX4_PARAM_EKF2_GPS_CTRL=7 PX4_PARAM_EKF2_BARO_CTRL=1 PX4_PARAM_EKF2_HGT_REF=1
    export PX4_PARAM_EKF2_EV_CTRL=0 PX4_PARAM_EKF2_MAG_TYPE=0
    export PX4_PARAM_EKF2_EVP_NOISE=0.1 PX4_PARAM_EKF2_EV_NOISE_MD=0
    ;;
  *)
    printf 'PX4_SIH_VISION_SOURCE 必须是 sih、topic 或 disabled。\n' >&2
    exit 1
    ;;
esac
export PX4_PARAM_MAV_0_BROADCAST=0 PX4_PARAM_MAV_1_BROADCAST=0 PX4_PARAM_MAV_2_BROADCAST=0
export LD_PRELOAD="$loopback_library${LD_PRELOAD:+:$LD_PRELOAD}"

printf '启动 PX4 SITL Quad X。在本终端按 Ctrl+C 退出。\n'
exec "$px4_build/bin/px4" -d -s drone6d-startup.sh -w "$runtime" "$px4_build/etc"
