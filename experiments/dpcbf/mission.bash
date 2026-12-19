# Shared by the three host-side mission scripts. Each starts one controller.
if (( $# > 1 )); then
  echo "Usage: $0 [--simulate|--show-config]" >&2
  exit 2
fi
compose=(docker compose -f docker-compose.dpcbf.yaml)
case "${1:-}" in
  --simulate)
    echo "Isolated PX4 simulation with $OBSTACLE_COUNT virtual obstacles."
    exec bash colcon_ws/src/dpcbf_controller/scripts/test_docker.sh "$OBSTACLE_COUNT"
    ;;
  --show-config)
    exec "${compose[@]}" config
    ;;
  "")
    echo "DPCBF with $OBSTACLE_COUNT virtual obstacles. Wait for WARMUP DONE and PX4 STATE READY before Start Mission."
    # Rebuild from this checkout. A shared container name prevents two presets running together.
    exec "${compose[@]}" run --rm --build --no-deps --name groundstation-dpcbf-mission dpcbf
    ;;
  *)
    echo "Usage: $0 [--simulate|--show-config]" >&2
    exit 2
    ;;
esac
