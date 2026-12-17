#!/usr/bin/env bash
# External-baseline campaign: the three stock Nav2 controllers (DWB, MPPI, RPP)
# plus the proposed controller, measured with the same protocol, map, planner,
# costmaps, goal checker and 15 Hz loop as the ablation suite.
#
#   tools/run_external_suite.sh [--variants "dwb mppi rpp"] [--repeats N]
#                               [--phases "0 6 12"] [--out DIR] [scenario ...]
#
# Every episode starts a fresh simulation (fresh AMCL, fresh odometry) and runs
# one navigation goal. The per-cycle compute time of the stock controllers is
# recorded through the timing proxy (adaptive_dwa_controller/ProfiledController),
# so all four methods report the same telemetry.

set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${ROOT}/results/external"
PARAMS_DIR="/tmp/adaptive_dwa_external_params"
DOMAIN="${ROS_DOMAIN_ID:-47}"
VARIANTS=(dwb mppi rpp proposed)
PROPOSED_PARAMS=""

REPEATS=1
RUN_OFFSET=0
PHASES=()
SCENARIOS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --variants) read -r -a VARIANTS <<< "${2:?--variants needs a value}"; shift 2 ;;
    --repeats) REPEATS="${2:?--repeats needs a value}"; shift 2 ;;
    --run-offset) RUN_OFFSET="${2:?--run-offset needs a value}"; shift 2 ;;
    --phases) read -r -a PHASES <<< "${2:?--phases needs a value}"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --params) PROPOSED_PARAMS="$2"; shift 2 ;;
    -h|--help) echo "usage: $0 [--variants \"dwb mppi rpp proposed\"] [--repeats N] [--run-offset N] [--phases \"0 6 12\"] [--out DIR] [--params FILE] [scenario ...]"; exit 0 ;;
    *) SCENARIOS+=("$1"); shift ;;
  esac
done
if [[ -n "${PROPOSED_PARAMS}" ]]; then
  case "${PROPOSED_PARAMS}" in
    /*) ;;
    *) PROPOSED_PARAMS="${ROOT}/${PROPOSED_PARAMS}" ;;
  esac
fi
if [[ ${#SCENARIOS[@]} -eq 0 ]]; then
  SCENARIOS=(open_hall narrow_corridor intersection dense_obstacles \
             intersection_slow intersection_fast)
fi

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
  read -r sx sy syaw dynamic timeout_s < <(python3 - "${scenario_file}" <<'PY'
import json, sys
data = json.load(open(sys.argv[1]))
print(data["start"][0], data["start"][1], data["start"][2],
      1 if data.get("obstacle") else 0, int(float(data.get("timeout", 150.0))) + 50)
PY
)

  for variant in "${VARIANTS[@]}"; do
    params="${ROOT}/src/adaptive_dwa_bringup/config/nav2_params.yaml"
    if [[ "${variant}" == "proposed" && -n "${PROPOSED_PARAMS}" ]]; then
      params="${PROPOSED_PARAMS}"
    elif [[ "${variant}" != "proposed" ]]; then
      params="${PARAMS_DIR}/${variant}.yaml"
      python3 "${ROOT}/tools/make_external_params.py" "${variant}" "${params}" >/dev/null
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

        echo "=== ${scenario} / ${tag} (dynamic_obstacle=${dynamic}) $(date +%H:%M:%S) ==="
        for attempt in 1 2; do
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
          status="$(python3 -c "
import json, sys
try:
    print(json.load(open(sys.argv[1]))['status'])
except Exception:
    print('missing')
" "${OUT}/${tag}_${scenario}.json" 2>/dev/null)"
          if [[ "${status}" != "no_server" && "${status}" != "rejected" && \
                "${status}" != "missing" ]]; then
            break
          fi
          echo "  episode not usable (status=${status}), retrying (${attempt}/2)"
          rm -f "${OUT}/${tag}_${scenario}.json" "${OUT}/${tag}_${scenario}.csv"
        done
      done
    done
  done
done

echo "results in ${OUT}"
