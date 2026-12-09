# Design memo (public repo, 2026-12)
# Role: small ROS message helpers (frame ids, stamps, best-effort QoS) of the communication tests.
# In/out: message headers -> (kind, seq) / ns; used by g1_human_link only when it subscribes to the human pose topic (real runs).
# Why: numpy + stdlib only, so the system python and Isaac's python import the same file.
"""step3_msgs.py — 3단계 통신 시험용 가짜 메시지 생성·검증 (시스템 Python 과 Isaac Python 이 같이 import)

numpy·표준 라이브러리만 사용. 메시지 정의(hrc_interfaces)는 바꾸지 않는다.

순번·시각 표기 (메시지 정의를 바꾸지 않고 기존 필드 활용):
  header.stamp     = 발행 직전 time.time_ns() (같은 PC 의 벽시계)
  header.frame_id  = "step3/<kind>/<seq>"   (시험 표시용. 실제 sensing 노드는 "azure_kinect_base")

값 규칙: float32 에서 정확히 표현되는 값만 쓴다 (곱 0.5·정수 덧셈) → 받은 값과 기대값을 비트 단위로 비교 가능.
HumanPose 크기는 실제 sensing_node.py 가 채우는 크기와 같다 (0단계 보고서 6.3절):
  body_full_pose 66, global_trans 3, smpl_joint 135, smpl_vertices 20670, smpl_betas 10, centorid_24 0, image 비움
HumanDynamicsState: 19 body part (human_dynamics_node.py 와 같은 개수), positions/velocities 각 57
JointState: Franka 9 관절 이름
"""
BEST_EFFORT_QOS_DEPTH = 5  # sensing_node.py 의 /hrc/human_pose QoS (KEEP_LAST 5, BEST_EFFORT, VOLATILE)


def frame_id(kind, seq):
    return f"step3/{kind}/{seq}"


def parse_frame_id(fid):
    try:
        _, kind, seq = fid.split("/")
        return kind, int(seq)
    except Exception:
        return None, -1


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


# ---------------- HumanPose ----------------
# ---------------- HumanDynamicsState ----------------
# ---------------- JointState (3-1: 규칙 값) ----------------
def best_effort_qos():
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=BEST_EFFORT_QOS_DEPTH,
                      reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
