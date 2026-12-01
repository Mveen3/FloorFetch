import argparse
import json

from .calibration import identify
from .dataset import benchmark, validate


def main():
    parser = argparse.ArgumentParser(
        description="Assistive mobile manipulation benchmark"
    )
    actions = parser.add_subparsers(dest="action", required=True)
    run = actions.add_parser("benchmark")
    run.add_argument("--placements", type=int, default=1)
    run.add_argument("--seed", type=int, default=42)
    run.add_argument("--output", required=True)
    run.add_argument("--planner", choices=["grid", "nav2"], default="grid")
    verify = actions.add_parser("validate")
    verify.add_argument("folder")
    verify.add_argument("--check-source", action="store_true")
    fit = actions.add_parser("calibrate")
    fit.add_argument("train")
    fit.add_argument("held_out")
    fit.add_argument(
        "--source", choices=["synthetic", "simulation", "hardware"], required=True
    )
    demo = actions.add_parser("demo")
    demo.add_argument(
        "--object", choices=["remote", "carton", "pencil_case"], default="remote"
    )
    demo.add_argument(
        "--policy", choices=["fixed", "depth_corrected"], default="depth_corrected"
    )
    demo.add_argument("--pixel", nargs=2, type=int, metavar=("U", "V"))
    demo.add_argument("--save-view")
    args = parser.parse_args()
    if args.action == "demo":
        from .selection import demo

        result = demo(args.object, args.policy, args.pixel, args.save_view)
    elif args.action == "validate":
        result = {"validated_episodes": validate(args.folder, args.check_source)}
    elif args.action == "calibrate":
        result = identify(args.train, args.held_out, args.source)
    elif args.planner == "nav2":
        from .ros_bridge import Nav2Planner

        with Nav2Planner() as planner:
            result = benchmark(args.output, args.placements, args.seed, planner)
    else:
        result = benchmark(args.output, args.placements, args.seed)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
