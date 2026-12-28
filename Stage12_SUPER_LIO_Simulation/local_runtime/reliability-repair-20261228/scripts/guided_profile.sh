# Pair each supported planner version with its unchanged FCU limits.
stage12_guided_profile() {
    case "${1##*/}" in
        super_planner_sitl_2ms.yaml|super_planner_repair_2ms.yaml)
            echo guided_limits_pva_2ms_pos22.parm ;;
        super_planner_sitl_4ms.yaml|super_planner_repair_4ms.yaml)
            echo guided_limits_pva_4ms_pos26_yaw150.parm ;;
        *) echo 'Unknown planner profile: set EXTRA_PARMS explicitly' >&2; return 2 ;;
    esac
}
