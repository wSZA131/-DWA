#!/usr/bin/env bash
# Full Gazebo ablation suite: scenarios x controller variants x repeats.
#
#   tools/run_gazebo_suite.sh [--repeats N] [--phases "0 3 6 9 12"] [scenario ...]
#
# Every episode starts a fresh simulation (fresh AMCL, fresh odometry) and runs
# one navigation goal, so episodes are independent. Results land in
# results/gazebo/<variant>_<scenario>.{csv,json} plus summary.csv; repeated runs
# are tagged _r<k> and dynamic-obstacle phases _p<delay>, both of which
# tools/summarise_gazebo.py collapses back to the controller name.

set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${ROOT}/results/gazebo"
PARAMS_DIR="/tmp/adaptive_dwa_params"
DOMAIN="${ROS_DOMAIN_ID:-47}"
# The four conditions of the paper's ablation protocol, all generated from the
# same nav2_params.yaml by tools/make_variant_params.py.
VARIANTS=(baseline adaptive_horizon adaptive_weight proposed)

REPEATS=1
RUN_OFFSET=0
PHASES=()
SCENARIOS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --repeats) REPEATS="${2:?--repeats needs a value}"; shift 2 ;;
    # Start numbering repeats at RUN_OFFSET+1 so that extra repetitions can be
    # appended to an existing result set without overwriting _r1/_r2.
    --run-offset) RUN_OFFSET="${2:?--run-offset needs a value}"; shift 2 ;;
    --phases) read -r -a PHASES <<< "${2:?--phases needs a value}"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    -h|--help) echo "usage: $0 [--repeats N] [--run-offset N] [--phases \"0 3 6\"] [--out DIR] [scenario ...]"; exit 0 ;;
    *) SCENARIOS+=("$1"); shift ;;
  esac
done
if [[ ${#SCENARIOS[@]} -eq 0 ]]; then
  SCENARIOS=(open_hall narrow_corridor intersection dense_obstacles \
             intersection_slow intersection_fast)
fi

# Relative --out values are resolved against the workspace root.
case "${OUT}" in
  /*) ;;
  *) OUT="${ROOT}/${OUT}" ;;
esac

mkdir -p "${OUT}" "${PARAMS_DIR}"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "${ROOT}/install/setup.bash"
export ROS_DOMAIN_ID="${DOMAIN}"

for scenario in "${SCENARIOS[@]}"; do
  scenario_file="${ROOT}/scenarios/${scenario}.json"
  # start pose, whether the layout has a patrolling obstacle, and the episode
  # timeout used by the recorder (so the wrapper does not cut a run short)
  read -r sx sy syaw dynamic timeout_s < <(python3 - "${scenario_file}" <<'PY'
import json, sys
data = json.load(open(sys.argv[1]))
print(data["start"][0], data["start"][1], data["start"][2],
      1 if data.get("obstacle") else 0, int(float(data.get("timeout", 150.0))) + 50)
PY
)

  for variant in "${VARIANTS[@]}"; do
    params="${ROOT}/src/adaptive_dwa_bringup/config/nav2_params.yaml"
    if [[ "${variant}" != "proposed" ]]; then
      params="${PARAMS_DIR}/${variant}.yaml"
      python3 "${ROOT}/tools/make_variant_params.py" "${variant}" "${params}" >/dev/null
    fi

    for ((run = 1; run <= REPEATS; run++)); do
      actual_run=$((RUN_OFFSET + run))
      if [[ ${REPEATS} -gt 1 || ${RUN_OFFSET} -gt 0 ]]; then
        base_tag="${variant}_r${actual_run}"
      else
        base_tag="${variant}"
      fi

      delays=(0)
      if [[ ${dynamic} -eq 1 && ${#PHASES[@]} -gt 0 ]]; then
        delays=("${PHASES[@]}")
      fi

      for delay in "${delays[@]}"; do
        tag="${base_tag}"
        if [[ ${dynamic} -eq 1 && ${#PHASES[@]} -gt 0 ]]; then
          tag="${base_tag}_p${delay}"
        fi

        echo "=== ${scenario} / ${tag} (dynamic_obstacle=${dynamic}) ==="
        "${ROOT}/tools/sim_ctl.sh" start "${scenario}" "${params}" "${sx}" "${sy}" "${syaw}"
        sleep 40
        timeout "${timeout_s}" ros2 run adaptive_dwa_eval nav_experiment --ros-args \
          -p scenario_file:="${scenario_file}" \
          -p label:="${tag}" \
          -p output_dir:="${OUT}" \
          -p start_delay:="$(printf '%.1f' "${delay}")" \
          -p ground_truth_topic:="/ground_truth/${scenario}" \
          || echo "  episode ended without a summary"
        "${ROOT}/tools/sim_ctl.sh" stop
        sleep 2
      done
    done
  done
done

echo "results in ${OUT}"
