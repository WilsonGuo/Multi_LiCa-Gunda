#!/usr/bin/env python3
import argparse
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml

from .multi_lidar_calibrator import average_transformation_matrices
from .calibration.Geometry import TransformationMatrix


def natural_sort_key(value):
    """Sort names so 2_hall comes before 10_outdoor."""
    return [
        int(part) if part.isdigit() else part.casefold()
        for part in re.split(r"(\d+)", value)
    ]


def discover_bags(bag_directory):
    """Discover one bag at the root or bags in its direct child directories."""
    bag_directory = os.path.abspath(os.path.expanduser(bag_directory))
    if not os.path.isdir(bag_directory):
        raise FileNotFoundError(f"bag_directory不存在: {bag_directory}")

    if os.path.isfile(os.path.join(bag_directory, "metadata.yaml")):
        return [
            {
                "name": os.path.basename(os.path.normpath(bag_directory)),
                "bag_path": bag_directory,
            }
        ]

    scenes = []
    for entry in os.scandir(bag_directory):
        if entry.is_dir() and os.path.isfile(os.path.join(entry.path, "metadata.yaml")):
            scenes.append({"name": entry.name, "bag_path": entry.path})
    scenes.sort(key=lambda scene: natural_sort_key(scene["name"]))
    if not scenes:
        raise ValueError(
            f"未在目录的一级子目录中发现有效ROS 2 bag: {bag_directory}"
        )
    return scenes


def validate_bag(scene, required_topics, minimum_messages):
    """Validate required topic presence and message counts from metadata.yaml."""
    metadata_path = os.path.join(scene["bag_path"], "metadata.yaml")
    with open(metadata_path, "r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    information = document.get("rosbag2_bagfile_information", {})
    topic_counts = {}
    for item in information.get("topics_with_message_count", []):
        metadata = item.get("topic_metadata", {})
        topic_counts[metadata.get("name")] = int(item.get("message_count", 0))

    missing = [topic for topic in required_topics if topic not in topic_counts]
    if missing:
        raise ValueError(f"缺少目标Topic: {', '.join(missing)}")
    insufficient = {
        topic: topic_counts[topic]
        for topic in required_topics
        if topic_counts[topic] < minimum_messages
    }
    if insufficient:
        details = ", ".join(f"{topic}={count}" for topic, count in insufficient.items())
        raise ValueError(
            f"消息数量不足，需要每路至少{minimum_messages}条，当前: {details}"
        )
    return topic_counts


def parse_result_file(path):
    with open(path, "r", encoding="utf-8") as stream:
        text = stream.read()

    matrix_match = re.search(
        r"calibrated transformation matrix:\s*\n"
        r"(\[\[.*?\]\])",
        text,
        flags=re.DOTALL,
    )
    if matrix_match is None:
        raise RuntimeError(f"结果中缺少变换矩阵: {path}")
    values = np.fromstring(
        matrix_match.group(1).replace("[", " ").replace("]", " "), sep=" "
    )
    if values.size != 16:
        raise RuntimeError(f"无法解析4x4变换矩阵: {path}")

    fitness_match = re.search(r"fitness(?: mean)?:\s*([-+0-9.eE]+)", text)
    rmse_match = re.search(r"inlier_rmse(?: mean)?:\s*([-+0-9.eE]+)", text)
    return {
        "matrix": values.reshape(4, 4),
        "fitness": float(fitness_match.group(1)) if fitness_match else float("nan"),
        "rmse": float(rmse_match.group(1)) if rmse_match else float("nan"),
    }


def rotation_distance_degrees(first, second):
    """Return the shortest angular distance between two transform rotations."""
    delta = first[:3, :3].T @ second[:3, :3]
    cosine = np.clip((np.trace(delta) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.rad2deg(np.arccos(cosine)))


def transformation_distance(first, second):
    translation = float(np.linalg.norm(first[:3, 3] - second[:3, 3]))
    return translation, rotation_distance_degrees(first, second)


def matrix_to_parameter(matrix):
    transform = TransformationMatrix.from_matrix(matrix)
    values = np.concatenate(
        (transform.translation.as_arr(), transform.rotation.as_arr(degrees=True))
    )
    return "[" + ",".join(f"{value:.12g}" for value in values) + "]"


def parameter_matrix(path, frame_id):
    with open(path, "r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    try:
        values = document["/**"]["ros__parameters"][frame_id]
    except (KeyError, TypeError) as error:
        raise ValueError(f"参数文件中缺少 {frame_id}: {path}") from error
    if not isinstance(values, list) or len(values) != 6:
        raise ValueError(f"{frame_id} 必须是6元素数组: {path}")
    from .calibration.Geometry import Translation, Rotation
    return TransformationMatrix(
        Translation(*values[:3]), Rotation(*values[3:], degrees=True)
    ).matrix


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def run_scene(
    config,
    scene,
    index,
    total,
    phase,
    params_file,
    frame_count,
    runs_count,
    initial_matrix=None,
):
    name = str(scene["name"])
    if re.fullmatch(r"[A-Za-z0-9_-]+", name) is None:
        raise ValueError(
            f"场景名称只能包含字母、数字、下划线和短横线: {name}"
        )
    bag_path = os.path.abspath(os.path.expanduser(str(scene["bag_path"])))
    if not os.path.exists(os.path.join(bag_path, "metadata.yaml")):
        raise FileNotFoundError(f"场景 {name} 不是有效的ROS 2 bag目录: {bag_path}")

    output_root = config["output_dir"]
    if phase == "initial":
        scene_output = os.path.join(output_root, "initial", name)
    else:
        scene_output = os.path.join(output_root, "scenes", name)
    os.makedirs(scene_output, exist_ok=True)
    result_file = os.path.join(scene_output, "results.txt")
    log_file = os.path.join(scene_output, "calibration.log")

    calibrator_command = [
        "ros2", "run", "multi_lidar_calibrator", "multi_lidar_calibrator",
        "--ros-args",
        "--params-file", config["common_params_file"],
        "--params-file", params_file,
        "-p", f"frame_count:={int(frame_count)}",
        "-p", f"runs_count:={int(runs_count)}",
        "-p", f"output_dir:={scene_output}{os.sep}",
        "-p", "results_file:=results.txt",
    ]
    if initial_matrix is not None:
        calibrator_command.extend(
            [
                "-p",
                f"{config['source_frame_id']}:="
                f"{matrix_to_parameter(initial_matrix)}",
            ]
        )
    bag_command = [
        "ros2", "bag", "play", bag_path,
        "--rate", str(float(config["playback_rate"])),
        "--loop",
        "--disable-keyboard-controls",
        "--wait-for-all-acked", "1000",
        "--topics", *config["topics"],
    ]

    phase_text = "粗标定" if phase == "initial" else "精标定"
    print(f"[{index}/{total}] 开始{phase_text}场景: {name}", flush=True)
    calibrator = None
    player = None
    with open(log_file, "w", encoding="utf-8") as log:
        try:
            calibrator = subprocess.Popen(
                calibrator_command, stdout=log, stderr=subprocess.STDOUT, text=True
            )
            time.sleep(float(config["startup_delay"]))
            if calibrator.poll() is not None:
                raise RuntimeError(f"场景 {name} 标定节点启动失败，请查看 {log_file}")
            player = subprocess.Popen(bag_command)
            return_code = calibrator.wait(timeout=float(config["scene_timeout"]))
            if return_code != 0:
                raise RuntimeError(
                    f"场景 {name} 标定失败（退出码 {return_code}），请查看 {log_file}"
                )
        finally:
            stop_process(player)
            stop_process(calibrator)

    if not os.path.exists(result_file):
        raise RuntimeError(f"场景 {name} 没有生成结果文件: {result_file}")
    result = parse_result_file(result_file)
    result["name"] = name
    result["bag_path"] = bag_path
    print(f"[{index}/{total}] 完成{phase_text}场景: {name}", flush=True)
    return result


def choose_initial_scene(config):
    requested = str(config.get("initial_scene", "auto"))
    if requested == "auto":
        return config["scenes"][0]
    for scene in config["scenes"]:
        if scene["name"] == requested:
            return scene
    names = ", ".join(scene["name"] for scene in config["scenes"])
    raise ValueError(f"initial_scene不存在: {requested}；可用场景: {names}")


def reject_outliers(config, results):
    """Reject scene results far from the preliminary multi-scene mean."""
    if not bool(config.get("reject_outliers", True)) or len(results) < 3:
        return results, []
    # Use the medoid rather than the arithmetic mean so one bad scene cannot
    # pull the reference far away from the cluster of valid scenes.
    scores = []
    for candidate in results:
        score = 0.0
        for other in results:
            translation, rotation = transformation_distance(
                candidate["matrix"], other["matrix"]
            )
            score += translation + np.deg2rad(rotation)
        scores.append(score)
    center = results[int(np.argmin(scores))]["matrix"]
    accepted = []
    rejected = []
    for result in results:
        translation, rotation = transformation_distance(center, result["matrix"])
        result["distance_to_preliminary_mean_m"] = translation
        result["angle_to_preliminary_mean_deg"] = rotation
        if (
            translation > float(config["outlier_translation_threshold"])
            or rotation > float(config["outlier_rotation_threshold_deg"])
        ):
            rejected.append(result)
        else:
            accepted.append(result)
    if not accepted:
        raise RuntimeError("所有精标场景均被判定为离群值")
    return accepted, rejected


def write_verify_transform(path, matrix, parent_frame_id, child_frame_id):
    """Atomically update verification.transform and keep a recoverable backup."""
    if not np.all(np.isfinite(matrix)):
        raise ValueError("最终外参包含NaN或Inf，不更新验证配置")
    with open(path, "r", encoding="utf-8") as stream:
        text = stream.read()
    document = yaml.safe_load(text)
    try:
        verification = document["verification"]
        transform = verification["transform"]
    except (KeyError, TypeError) as error:
        raise ValueError(f"验证配置缺少 verification.transform: {path}") from error
    if not isinstance(transform, list) or len(transform) != 6:
        raise ValueError(f"verification.transform必须为6元素数组: {path}")
    if verification.get("parent_frame_id") != parent_frame_id:
        raise ValueError(
            f"验证配置parent_frame_id不匹配: {verification.get('parent_frame_id')}"
        )
    if verification.get("child_frame_id") != child_frame_id:
        raise ValueError(
            f"验证配置child_frame_id不匹配: {verification.get('child_frame_id')}"
        )

    values = matrix_to_parameter(matrix)
    updated, count = re.subn(
        r"^(\s*transform\s*:\s*)\[[^\n]*\](\s*(?:#.*)?)$",
        rf"\g<1>{values}\g<2>",
        text,
        count=1,
        flags=re.MULTILINE,
    )
    if count != 1:
        raise ValueError(f"无法定位verification.transform: {path}")

    backup_path = path + ".bak"
    shutil.copy2(path, backup_path)
    descriptor, temporary_path = tempfile.mkstemp(
        prefix=".params_verify.", suffix=".tmp", dir=os.path.dirname(path)
    )
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(updated)
            stream.flush()
            os.fsync(stream.fileno())
        shutil.copymode(path, temporary_path)
        os.replace(temporary_path, path)
    finally:
        if os.path.exists(temporary_path):
            os.unlink(temporary_path)
    return backup_path


def update_verify_configs(config, matrix):
    """Update source config and the installed copy used by the default launch."""
    source_path = config["verify_params_file"]
    targets = [source_path]
    try:
        from ament_index_python.packages import get_package_share_directory

        installed_path = os.path.join(
            get_package_share_directory("multi_lidar_calibrator"),
            "config",
            "params_verify.yaml",
        )
        if os.path.realpath(installed_path) != os.path.realpath(source_path):
            targets.append(installed_path)
    except Exception as error:
        print(f"警告：无法定位安装空间验证配置: {error}", file=sys.stderr)

    updated = []
    for path in targets:
        if not os.path.isfile(path):
            raise FileNotFoundError(f"验证配置不存在: {path}")
        backup = write_verify_transform(
            path,
            matrix,
            config["target_frame_id"],
            config["source_frame_id"],
        )
        updated.append((path, backup))
        print(f"params_verify.yaml已更新: {path}（备份: {backup}）", flush=True)
    return updated


def write_multiscene_result(config, initial_scene, initial_result, results, rejected, failures):
    average_matrix = average_transformation_matrices(
        [result["matrix"] for result in results]
    )
    average_transform = TransformationMatrix.from_matrix(average_matrix)
    fitness = np.array([result["fitness"] for result in results], dtype=float)
    rmse = np.array([result["rmse"] for result in results], dtype=float)

    lines = [
        "bag calibration summary:",
        f"initial scene: {initial_scene['name']}",
        f"initial fitness: {initial_result['fitness']}",
        f"initial inlier_rmse: {initial_result['rmse']}",
        f"initial transformation matrix:\n{initial_result['matrix']}",
        f"discovered scenes: {len(results) + len(rejected) + len(failures)}",
        f"successful scenes: {len(results)}",
        f"rejected outlier scenes: {len(rejected)}",
        f"failed scenes: {len(failures)}",
    ]
    for result in results:
        lines.append(
            f"scene {result['name']}: fitness={result['fitness']}, "
            f"inlier_rmse={result['rmse']}, bag={result['bag_path']}"
        )
    for failure in failures:
        lines.append(
            f"failed scene {failure['name']}: {failure['error']}, "
            f"bag={failure['bag_path']}"
        )
    for result in rejected:
        lines.append(
            f"rejected scene {result['name']}: "
            f"translation_to_mean={result['distance_to_preliminary_mean_m']}, "
            f"rotation_to_mean_deg={result['angle_to_preliminary_mean_deg']}, "
            f"bag={result['bag_path']}"
        )
    lines.append(f"averaged calibration info ({len(results)} scenes):")
    lines.extend(
        [
            f"{config['source_frame_id']} to {config['target_frame_id']} calibration",
            f"calibrated xyz = {average_transform.translation}",
            f"calibrated rpy = {average_transform.rotation.__str__(True)}",
            f"fitness mean: {np.nanmean(fitness)}, std: {np.nanstd(fitness)}",
            f"inlier_rmse mean: {np.nanmean(rmse)}, std: {np.nanstd(rmse)}",
            f"calibrated transformation matrix:\n{average_matrix}",
        ]
    )
    output_path = os.path.join(config["output_dir"], config["results_file"])
    os.makedirs(config["output_dir"], exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")
    print("\n".join(lines), flush=True)
    print(f"bag标定最终结果: {output_path}", flush=True)
    if bool(config.get("update_verify_params", True)):
        update_verify_configs(config, average_matrix)


def load_config(path):
    with open(path, "r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or "bag_calibration" not in document:
        raise ValueError("配置文件必须包含 bag_calibration 节点")
    config = document["bag_calibration"]
    base_dir = os.path.dirname(os.path.abspath(path))
    for key in (
        "bag_directory",
        "common_params_file",
        "init_params_file",
        "calibration_params_file",
        "verify_params_file",
        "output_dir",
    ):
        value = os.path.expanduser(str(config[key]))
        if not os.path.isabs(value):
            value = os.path.abspath(os.path.join(base_dir, value))
        config[key] = value
    for key in ("common_params_file", "init_params_file", "calibration_params_file"):
        if not os.path.isfile(config[key]):
            raise FileNotFoundError(f"参数文件不存在: {config[key]}")
    config.setdefault("source_frame_id", "livox_frame_145")
    config.setdefault("target_frame_id", "livox_frame_183")
    config.setdefault("initial_scene", "auto")
    config.setdefault("init_frame_count", config.get("frame_count", 30))
    config.setdefault("init_runs", 1)
    config.setdefault("init_min_fitness", 0.2)
    config.setdefault("init_max_translation_correction", 1.0)
    config.setdefault("init_max_rotation_correction_deg", 60.0)
    config.setdefault("calib_max_translation_from_init", 0.5)
    config.setdefault("calib_max_rotation_from_init_deg", 30.0)
    config.setdefault("reject_outliers", True)
    config.setdefault("outlier_translation_threshold", 0.25)
    config.setdefault("outlier_rotation_threshold_deg", 10.0)
    config["scenes"] = discover_bags(config["bag_directory"])
    return config


def main():
    parser = argparse.ArgumentParser(description="Multi-LiCa ROS 2 bag多场景标定")
    parser.add_argument("--config", required=True, help="多场景YAML配置文件")
    args = parser.parse_args()
    try:
        config = load_config(args.config)
        initial_scene = choose_initial_scene(config)
        initial_required = int(config["init_frame_count"]) * int(config["init_runs"])
        initial_counts = validate_bag(initial_scene, config["topics"], initial_required)
        print(
            f"粗标定场景已验证 {initial_scene['name']}: "
            + ", ".join(
                f"{topic}={initial_counts[topic]}" for topic in config["topics"]
            ),
            flush=True,
        )
        manual_matrix = parameter_matrix(
            config["init_params_file"], config["source_frame_id"]
        )
        initial_result = run_scene(
            config,
            initial_scene,
            1,
            1,
            "initial",
            config["init_params_file"],
            config["init_frame_count"],
            config["init_runs"],
        )
        if not np.isfinite(initial_result["fitness"]) or initial_result["fitness"] < float(
            config["init_min_fitness"]
        ):
            raise RuntimeError(
                f"粗标定fitness={initial_result['fitness']}低于阈值"
                f"{config['init_min_fitness']}"
            )
        init_translation, init_rotation = transformation_distance(
            manual_matrix, initial_result["matrix"]
        )
        if (
            init_translation > float(config["init_max_translation_correction"])
            or init_rotation > float(config["init_max_rotation_correction_deg"])
        ):
            raise RuntimeError(
                "粗标结果与人工初值偏差过大: "
                f"平移={init_translation:.4f}m，旋转={init_rotation:.2f}deg"
            )
        print(
            "粗标定通过: "
            f"fitness={initial_result['fitness']}, "
            f"相对人工初值平移修正={init_translation:.4f}m, "
            f"旋转修正={init_rotation:.2f}deg",
            flush=True,
        )

        results = []
        failures = []
        minimum_messages = int(config["frame_count"]) * int(config["runs_per_scene"])
        for index, scene in enumerate(config["scenes"], start=1):
            try:
                counts = validate_bag(scene, config["topics"], minimum_messages)
                print(
                    f"[{index}/{len(config['scenes'])}] 已验证 {scene['name']}: "
                    + ", ".join(f"{topic}={counts[topic]}" for topic in config["topics"]),
                    flush=True,
                )
                result = run_scene(
                    config,
                    scene,
                    index,
                    len(config["scenes"]),
                    "calibration",
                    config["calibration_params_file"],
                    config["frame_count"],
                    config["runs_per_scene"],
                    initial_result["matrix"],
                )
                translation, rotation = transformation_distance(
                    initial_result["matrix"], result["matrix"]
                )
                if (
                    translation > float(config["calib_max_translation_from_init"])
                    or rotation > float(config["calib_max_rotation_from_init_deg"])
                ):
                    raise RuntimeError(
                        "精标结果偏离粗标过大: "
                        f"平移={translation:.4f}m，旋转={rotation:.2f}deg"
                    )
                results.append(result)
            except Exception as error:
                failure = {
                    "name": scene["name"],
                    "bag_path": scene["bag_path"],
                    "error": str(error),
                }
                failures.append(failure)
                print(f"场景失败: {failure}", file=sys.stderr, flush=True)
                if not bool(config.get("continue_on_scene_failure", False)):
                    raise
        if not results:
            raise RuntimeError("没有成功完成的场景，无法生成最终结果")
        results, rejected = reject_outliers(config, results)
        write_multiscene_result(
            config, initial_scene, initial_result, results, rejected, failures
        )
    except Exception as error:
        print(f"多场景标定失败: {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
