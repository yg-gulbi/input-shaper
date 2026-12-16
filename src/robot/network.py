"""원격 ROS 2 검색 설정은 이 프로세스와 그 자식에게만 적용한다."""

from ipaddress import IPv4Address
import logging
import os


def main_controller(cfg, jog):
    """실기 main은 등록된 C-1 test_mode와 같은 제어기만 사용한다."""
    if (jog.get("robot_namespace") != "/dsr01" or jog.get("jog_gripper") != "c1_do"
            or jog.get("tcp_name") != "GripperDA_v1" or jog.get("tool_name") != "Tool Weight"
            or (jog.get("remote_ros") or {}).get("domain_id") != 10):
        raise ValueError("실기 main은 C-1 /dsr01 · 도메인 10 · GripperDA_v1 · Tool Weight 설정이 필요합니다.")
    keys = ("robot_namespace", "remote_ros", "jog_gripper", "tcp_name", "tool_name")
    return {**cfg, **{k: jog[k] for k in keys}}


def configure_local(domain=10):
    """공용 서버와 피어 설정을 가져오지 않고 이 PC에서만 검색한다."""
    for key in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_STATIC_PEERS",
                "ROS_LOCALHOST_ONLY", "FASTRTPS_DEFAULT_PROFILES_FILE",
                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_ENVIRONMENT_FILE", "CYCLONEDDS_URI"):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                      RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    logging.info("ROS domain=%s LOCALHOST", domain)


def configure_virtual(cfg, *, sodvir=False):
    """sodvir와 기존 프로젝트 전용 시뮬레이터를 명시적으로 구분한다."""
    configure_local(10 if sodvir else 182)
    namespace = "/dsr01" if sodvir else "/shaper_sim"
    logging.info("virtual namespace=%s RG2=off", namespace)
    return dict(cfg, robot_namespace=namespace, sodvir=sodvir, remote_ros=None, pickup_tcp_mm_deg=None,
                horizontal_speed_mm_s=min(cfg["horizontal_speed_mm_s"], 40.))


def configure_remote(cfg):
    network = cfg["remote_ros"]
    domain = network["domain_id"]
    server = network.get("discovery_server")
    peer = network.get("driver_pc_ip")
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError("remote_ros.domain_id 범위는 0~232입니다.")
    if server and peer:
        raise ValueError("discovery_server와 driver_pc_ip 중 하나만 지정하세요.")
    if server:
        address, port = server.lstrip(";").split(":")
        IPv4Address(address)
        if not port.isdecimal() or not 1 <= int(port) <= 65535:
            raise ValueError("Discovery Server 포트를 확인하세요.")
    elif peer:
        IPv4Address(peer)
    for key in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID=str(domain), RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET")
    if server:
        # 앞쪽 빈 슬롯도 서버 ID의 일부다.
        os.environ.update(ROS_DISCOVERY_SERVER=server, ROS_SUPER_CLIENT="TRUE")
    elif peer:
        os.environ.update(ROS_STATIC_PEERS=peer, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    logging.info("remote ROS domain=%s server=%s peer=%s namespace=%s",
                 domain, server, peer, cfg["robot_namespace"])
