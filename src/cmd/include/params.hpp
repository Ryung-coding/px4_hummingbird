#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace params {

static constexpr int RATE_HZ = 400;                                                    	// Gazebo 서보 복귀 타이머 주파수 [Hz]

// Common servo parameters -----------------------------------------------
static constexpr double BETA_LIMIT = M_PI;                                             	// 베타 조인트 명령 각도 한계 [rad]
static constexpr double ALPHA_LIMIT = M_PI / 9.0;                                      	// 알파 조인트 명령 각도 한계 [rad]

static constexpr double DDS_RECEIVE_TIMEOUT_SEC = 0.5;                                 	// 서보 입력이 끊긴 것으로 판정하는 시간 [s]
static constexpr double SERVO_RETURN_TIME_SEC = 5.0;                                   	// 통신 중단 후 조인트를 0으로 복귀시키는 시간 [s]
static constexpr int SERVO_PERIOD_US = static_cast<int>(1000000.0 / RATE_HZ);          	// 서보 타이머 주기 [µs]

// ActuatorServos control[0~1] = beta_1~beta_2 | ActuatorServos control[2~5] = alpha_1~alpha_4
// Gazebo keeps four beta joints: beta_1 drives front pair 1/4, beta_2 drives rear pair 2/3.
static constexpr std::array<const char *, 8> SERVO_TOPICS
{
  "joint_beta1", "joint_beta2", "joint_beta3", "joint_beta4",
  "joint_alpha1", "joint_alpha2", "joint_alpha3", "joint_alpha4"
};

static constexpr std::array<std::size_t, SERVO_TOPICS.size()> SERVO_CONTROL_INDEX
{
  0, 1, 1, 0, 2, 3, 4, 5
};                                                                                     	// Gazebo 조인트 순서에 대응하는 PX4 채널 번호 [-]

static constexpr std::array<double, SERVO_TOPICS.size()> SERVO_LIMIT
{
  BETA_LIMIT,   BETA_LIMIT,  BETA_LIMIT,  BETA_LIMIT,
  ALPHA_LIMIT, ALPHA_LIMIT, ALPHA_LIMIT, ALPHA_LIMIT
};

// RGB-D baseline --------------------------------------------------------
static constexpr std::array<double, 3> Goal_pos{9.0, 0.0, 1.5};                        	// ENU 목표 위치 [m]

static constexpr double GRID_RESOLUTION_M = 0.10;                                      	// 지도 셀 크기 [m]
static constexpr double GRID_HALF_EXTENT_M = 12.0;                                     	// 지도 반폭 [m]

static constexpr double BODY_RADIUS_M = 0.35;                                          	// 기체 반폭 및 수평 여유 [m]
static constexpr double COLLISION_MARGIN_M = 0.06;                                     	// 장애물 추가 여유 [m]
static constexpr double BODY_HALF_HEIGHT_M = 0.15;                                     	// 비행 단면의 수직 여유 [m]

static constexpr std::size_t DEPTH_STRIDE = 8;                                         	// 사용할 점군 표본 간격 [-]
static constexpr double MIN_PROGRESS_M = 0.20;                                         	// 중간 목표의 최소 전진량 [m]
static constexpr double GOAL_TOLERANCE_M = 0.15;                                       	// 구간 도착 허용오차 [m]
static constexpr double MAX_LEG_M = 3.0;                                               	// 최대 구간 경로 길이 [m]

static constexpr double SPEED_MPS = 7.50;                                              	// 수평 속도 상한 [m/s]
static constexpr double ACCEL_MPS2 = 1.00;                                             	// 수평 가속도 상한 [m/s²]
static constexpr double WALL_SLOWDOWN_MARGIN_M = 0.08;                                 	// 저속 적용 추가 장애물 여유 [m]
static constexpr double WALL_SPEED_MPS = 4.00;                                         	// 벽 인접 구간 속도 상한 [m/s]
static constexpr double WALL_ACCEL_MPS2 = 1.00;                                        	// 벽 인접 구간 가속도 상한 [m/s²]
static constexpr double PLAN_SETTLE_SEC = 4.0;                                         	// 궤적 끝의 도착 대기 시간 [s]
static constexpr int COMMAND_HZ = 30;                                                  	// 외부 추종점 발행 주파수 [Hz]
static constexpr double MAP_TIMEOUT_SEC = 1.0;                                         	// 추종 중 지도 갱신 제한 시간 [s]
static constexpr double MAP_RECOVERY_SEC = 3.0;                                        	// 지도 갱신 중단 시 정지 유지 시간 [s]
static constexpr double VEHICLE_STATUS_TIMEOUT_SEC = 1.5;                              	// PX4 2 Hz 상태 수신 제한 시간 [s]
static constexpr double COMMAND_TIMEOUT_SEC = 0.5;                                     	// pose 및 추종점 유효 시간 [s]

// 3D A* and 6-DoF spline -------------------------------------------------
static constexpr std::array<double, 3> ATTITUDE_LIMIT{10.0, 60.0, -1.0}; // [deg], -1은 inf
static constexpr double ANGULAR_SPEED = 4.5;                                           	// 기체 각속도 상한 [rad/s]
static constexpr double ATTITUDE_TOLERANCE = 5.0 * M_PI / 180.0;                       	// 구간 도착 자세 허용오차 [rad]
static constexpr double VOLUME_HALF_HEIGHT_M = 1.2;                                    	// 시작 고도 기준 복셀 지도 반높이 [m]

// A*로 자유 복셀 경로를 구한 뒤 spline으로 위치와 자세를 연속화한다.
static constexpr double SEARCH_TIME_SEC = 0.18;                                        	// A* 탐색 시간 상한 [s]
static constexpr double SPLINE_OPT_TIME_SEC = 0.15;                                    	// spline 최적화 시간 상한 [s]
static constexpr double SPLINE_SPAN_M = 0.75;                                          	// spline 초깃길 분할 간격 상한 [m]
static constexpr double SPLINE_POSITION_STEP_M = 0.05;                                 	// 위치 최적화 초기 탐색 간격 [m]
static constexpr double SPLINE_ANGLE_STEP = 0.05;                                      	// 자세 최적화 초기 탐색 간격 [rad]

// Eq. (12), (17), (14) 순으로 접선, 곡률, jerk, 초깃길, 자세 변화 비용
static constexpr std::array<double, 5> SPLINE_WEIGHTS{0.10, 0.20, 0.02, 0.25, 0.25};   	// spline 비용 가중치 [-]

static constexpr double SUBGOAL_FORWARD_WEIGHT = 0.15;                                 	// 2D 목표 선정 전진 거리 가중치 [-]

// XY 각 축의 지도 셀 수 [-]
static constexpr int GRID_WIDTH = static_cast<int>(2.0 * GRID_HALF_EXTENT_M / GRID_RESOLUTION_M + 0.5);
static constexpr double VOLUME_UPPER_HEIGHT_M = 2.7;                                   	// 시작점 위 복셀 지도 높이 [m]
// 높이 방향의 복셀 층 수 [-]
static constexpr int VOLUME_LAYERS = static_cast<int>((VOLUME_HALF_HEIGHT_M + VOLUME_UPPER_HEIGHT_M) / GRID_RESOLUTION_M + 0.5);

// Active perception ------------------------------------------------------
// 장애물 뒤 미관측 복셀을 다시 볼 수 있는 위치와 자세를 우선한다.
static constexpr double AVP_STEP_M = 0.25;                                             	// 관측 시점 간격 [m]
static constexpr double AVP_ANGLE = 30.0 * M_PI / 180.0;                               	// 시점 탐색 각도 증분 [rad]
static constexpr double AVP_DIRECTION_FLOOR = 0.55;                                 	// 측면 폐색 탐색의 최소 방향 가중치 [-]
static constexpr double AVP_RAY_INTERVAL = 12.0 * M_PI / 180.0;                        	// 정보 이득 평가 각도 간격 [rad]
static constexpr double AVP_RAY_RANGE_M = 5.0;                                         	// 정보 이득 평가 거리 [m]
static constexpr double AVP_GAIN_MIN_HEIGHT_M = 0.25;                                  	// 바닥 제외 후 정보 이득 평가 최저 고도 [m]
static constexpr double AVP_SHADOW_DEPTH_M = 1.5;                                      	// 장애물 뒤 폐색 탐색 깊이 [m]
static constexpr int AVP_SHADOW_GAIN = 4;                                              	// 폐색 복셀 관측 점수 가중치 [-]
static constexpr double AVP_FRONTIER_WEIGHT = 0.50;                                 	// 일반 미관측 경계 가중치 [-]
static constexpr double AVP_GAIN_HEIGHT_BAND_M = 1.5;                               	// 목표 고도 위아래 관측 이득 감쇠 폭 [m]
static constexpr double AVP_RETREAT_WEIGHT = 0.35;                                   	// 목표에서 멀어지는 시점의 비용 [1/m]
static constexpr double AVP_TRANSLATION_WEIGHT = 0.30;                                 	// 정보 이득 점수의 이동 비용 가중치 [1/m]
static constexpr double AVP_TURN_WEIGHT = 0.25;                                        	// 정보 이득 점수의 회전 비용 가중치 [1/rad]

// PX4 Offboard ----------------------------------------------------------
static constexpr double TAKEOFF_RISE_M = 0.70;                                         	// 지상 출발 시 인계 전 최소 상승량 [m]
static constexpr double TAKEOFF_SETTLE_MPS = 0.15;                                     	// 이륙 안정화 수직 속도 한계 [m/s]
static constexpr double TAKEOFF_SETTLE_SEC = 0.50;                                     	// 이륙 안정화 유지 시간 [s]
static constexpr double YAW_ALIGNMENT_TAU_SEC = 1.0;                                   	// 비행 중 yaw 오프셋 보정 시정수 [s]
static constexpr double OFFBOARD_WARMUP_SEC = 1.25;                                    	// 모드 전환 전 setpoint 준비 시간 [s]
static constexpr double OFFBOARD_RETRY_SEC = 1.0;                                      	// 모드 전환 재요청 간격 [s]
static constexpr float PX4_CUSTOM_MODE_ENABLED = 1.0F;                                 	// 사용자 정의 모드 플래그 [-]
static constexpr float PX4_MAIN_MODE_OFFBOARD = 6.0F;                                  	// PX4 OFFBOARD 주 모드 번호 [-]
static constexpr unsigned PX4_SYSTEM_ID = 1;                                           	// SITL 시스템 ID [-]
static constexpr unsigned PX4_COMPONENT_ID = 1;                                        	// SITL 컴포넌트 ID [-]

// FNUG exploration -------------------------------------------------------
// 후보 i의 최종 목표 거리 d_i^tg로 미방문 이웃의 우선순위를 정한다.
static constexpr double FNUG_NEIGHBOR_M = 1.60;                                        	// 인접 분기 탐색 거리 [m]
static constexpr double FNUG_ARRIVAL_M = 0.20;                                         	// FNUG 구간 및 목표 도착 허용오차 [m]
static constexpr double FNUG_SCAN_YAW = M_PI / 2.0;                                    	// 막힌 분기의 방향 관측 간격 [rad]
static constexpr double FNUG_BACKTRACK_RETRY_SEC = 0.50;                               	// 후퇴 재계획 전 새 깊이 프레임 대기 시간 [s]
static constexpr int FNUG_BACKTRACK_RETRIES = 3;                                       	// 동일 부모 노드로 후퇴 재시도 횟수 [-]
static constexpr std::size_t FNUG_RECOVERY_HISTORY_SIZE = 64;                       	// 복귀 후보로 보관할 최근 실측 위치 수 [-]
static constexpr double FNUG_MERGE_M = 0.65;                                           	// 동일 분기 판정 거리 [m]

// DDS viewer logging -----------------------------------------------------
static constexpr char viewer_log_dir[] = "~/Desktop/view_log";                         	// 뷰어 로그 저장 경로 [-]
static constexpr char viewer_log_filename[] = "{timestamp}_.jsonl";                    	// 뷰어 로그 파일명 패턴 [-]

} // namespace params
