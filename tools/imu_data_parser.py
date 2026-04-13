from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Iterable, Optional


# 原始 IMU 数据在 ';' 后的有效载荷中，按逗号分割后的字段索引。
K_MIN_IMU_FIELD_COUNT = 11
K_TIMESTAMP_FIELD_INDEX = 3
K_ACC_Z_FIELD_INDEX = 5
K_ACC_Y_FIELD_INDEX = 6
K_ACC_X_FIELD_INDEX = 7
K_GYRO_Z_FIELD_INDEX = 8
K_GYRO_Y_FIELD_INDEX = 9
K_GYRO_X_FIELD_INDEX = 10

# 默认配置文件路径仍然相对于当前脚本定位，方便直接命令行运行。
TOOLS_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG_PATH = TOOLS_DIR / "imu_parser_config.json"
CSV_HEADER = ("timestamp", "acc_z", "acc_y", "acc_x", "gyro_z", "gyro_y", "gyro_x")
REQUIRED_CONFIG_KEYS = (
    "conversion_type",
    "before_dir",
    "after_dir",
    "overwrite_existing",
    "recursive_scan",
    "input_extensions",
    "type1_acc_scale",
    "type1_gyro_scale",
    "type2_acc_scale",
    "type2_gyro_scale",
    "gyro_deg_to_rad",
)


@dataclass
class IMUData:
    """表示一条完成字段提取和坐标轴映射后的 IMU 采样数据。"""

    timestamp: float = 0.0
    acc_z: float = 0.0
    acc_y: float = 0.0
    acc_x: float = 0.0
    gyro_z: float = 0.0
    gyro_y: float = 0.0
    gyro_x: float = 0.0

    def get_speed(self) -> float:
        """返回原流程中使用的平面角速度大小。"""
        return math.hypot(self.gyro_x, self.gyro_y)

    def get_timestamp(self) -> float:
        return self.timestamp

@dataclass
class ParserConfig:
    """从 JSON 配置文件加载的运行参数。"""

    conversion_type: str
    before_dir: str
    after_dir: str
    overwrite_existing: bool
    recursive_scan: bool
    input_extensions: tuple[str, ...]
    type1_acc_scale: float
    type1_gyro_scale: float
    type2_acc_scale: float
    type2_gyro_scale: float
    gyro_deg_to_rad: float


class IMUDataParser:
    def __init__(self, config: ParserConfig) -> None:
        self.config = config

    def ReadFile(self, file_path: str | Path) -> list[IMUData]:
        """读取原始 IMU 文本文件，并返回所有成功解析的数据。"""
        dataset: list[IMUData] = []
        path = Path(file_path)

        if not path.is_file():
            print(f"Failed to open IMU file: {path}")
            return dataset

        parsed_count = 0
        failed_count = 0

        with path.open("r", encoding="utf-8") as input_file:
            for line in input_file:
                data = self.ParseLine(line.rstrip("\r\n"))
                if data is None:
                    failed_count += 1
                    continue

                dataset.append(data)
                parsed_count += 1

        print(
            f"Loaded {path.name}: valid_records={parsed_count}, failed_records={failed_count}"
        )
        return dataset

    def OriginalToType1(self, original_data: Iterable[IMUData]) -> list[IMUData]:
        """按项目约定的 type1 比例系数缩放原始数据。"""
        dataset: list[IMUData] = []
        for data in original_data:
            converted = replace(data)
            self._scale_imu_vector(
                converted,
                self.config.type1_acc_scale,
                self.config.type1_gyro_scale,
            )
            dataset.append(converted)
        return dataset

    def OriginalToType2(self, original_data: Iterable[IMUData]) -> list[IMUData]:
        """按项目约定的 type2 比例系数缩放原始数据。"""
        dataset: list[IMUData] = []
        for data in original_data:
            converted = replace(data)
            self._scale_imu_vector(
                converted,
                self.config.type2_acc_scale,
                self.config.type2_gyro_scale * self.config.gyro_deg_to_rad,
            )
            dataset.append(converted)
        return dataset

    def ParseLine(self, raw_line: str) -> Optional[IMUData]:
        """解析单行原始文本；无效或字段不足的行会被忽略。"""
        semicolon_pos = raw_line.find(";")
        if semicolon_pos == -1:
            return None

        # 仅处理 ';' 之后按逗号分隔的有效数据区域。
        data_part = raw_line[semicolon_pos + 1 :]
        fields = [token for token in data_part.split(",") if token]
        if len(fields) < K_MIN_IMU_FIELD_COUNT:
            return None

        try:
            timestamp = self._parse_double_field(fields[K_TIMESTAMP_FIELD_INDEX])
            raw_acc_z = self._parse_double_field(fields[K_ACC_Z_FIELD_INDEX])
            raw_acc_y = -self._parse_double_field(fields[K_ACC_Y_FIELD_INDEX])
            raw_acc_x = self._parse_double_field(fields[K_ACC_X_FIELD_INDEX])

            raw_gyro_z = self._parse_double_field(fields[K_GYRO_Z_FIELD_INDEX])
            raw_gyro_y = -self._parse_double_field(fields[K_GYRO_Y_FIELD_INDEX])
            raw_gyro_x = self._parse_double_field(fields[K_GYRO_X_FIELD_INDEX])
        except (TypeError, ValueError):
            return None

        # 原始日志中的坐标轴顺序和符号约定与目标输出不同。
        # 这里保持与原有解析逻辑完全一致，避免改变历史结果。
        return IMUData(
            timestamp=timestamp,
            acc_x=raw_acc_y,
            acc_y=raw_acc_x,
            acc_z=-raw_acc_z,
            gyro_x=raw_gyro_y,
            gyro_y=raw_gyro_x,
            gyro_z=-raw_gyro_z,
        )

    @staticmethod
    def _parse_double_field(field: str) -> float:
        # 部分字段会在 '*' 后附带校验信息，数值转换时需要先截断。
        star_pos = field.find("*")
        if star_pos != -1:
            field = field[:star_pos]
        return float(field)

    @staticmethod
    def _scale_imu_vector(data: IMUData, acc_scale: float, gyro_scale: float) -> None:
        """原地应用单位缩放，避免重新构造采样对象。"""
        data.acc_x *= acc_scale
        data.acc_y *= acc_scale
        data.acc_z *= acc_scale
        data.gyro_x *= gyro_scale
        data.gyro_y *= gyro_scale
        data.gyro_z *= gyro_scale


def ensure_data_directories(before_dir: Path, after_dir: Path) -> None:
    """创建输入输出目录，保证新环境下也可以直接运行。"""
    before_dir.mkdir(parents=True, exist_ok=True)
    after_dir.mkdir(parents=True, exist_ok=True)


def write_csv(file_path: str | Path, dataset: Iterable[IMUData]) -> Path:
    """按固定列顺序将转换后的 IMU 数据写入 CSV。"""
    path = Path(file_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    with path.open("w", encoding="utf-8", newline="") as output_file:
        writer = csv.writer(output_file)
        writer.writerow(CSV_HEADER)
        for item in dataset:
            writer.writerow(
                [
                    item.timestamp,
                    item.acc_z,
                    item.acc_y,
                    item.acc_x,
                    item.gyro_z,
                    item.gyro_y,
                    item.gyro_x,
                ]
            )

    return path


def build_output_path(
    before_root: Path,
    after_root: Path,
    input_path: Path,
    output_type: str,
) -> Path:
    """在输出目录中镜像输入目录结构，生成对应的目标文件路径。"""
    relative_parent = input_path.parent.relative_to(before_root)
    suffix = "raw" if output_type == "raw" else f"type{output_type}"
    return after_root / relative_parent / f"{input_path.stem}_{suffix}.csv"


def load_config(config_path: Path) -> ParserConfig:
    """加载配置文件，并规范化转换流程中需要使用的参数。"""
    if not config_path.is_file():
        raise FileNotFoundError(f"Config file not found: {config_path}")

    with config_path.open("r", encoding="utf-8") as config_file:
        raw = json.load(config_file)

    missing_config_keys = [key for key in REQUIRED_CONFIG_KEYS if key not in raw]
    if missing_config_keys:
        raise KeyError(
            "Missing required config keys: " + ", ".join(missing_config_keys)
        )

    conversion_type = str(raw["conversion_type"])
    if conversion_type not in {"raw", "1", "2"}:
        raise ValueError("conversion_type must be one of: raw, 1, 2")

    before_dir = str(raw["before_dir"])
    after_dir = str(raw["after_dir"])
    overwrite_existing = bool(raw["overwrite_existing"])
    recursive_scan = bool(raw["recursive_scan"])
    # 这组比例系数属于设备/数据源参数，必须由配置文件显式提供，避免在代码中硬编码。
    type1_acc_scale = float(raw["type1_acc_scale"])
    type1_gyro_scale = float(raw["type1_gyro_scale"])
    type2_acc_scale = float(raw["type2_acc_scale"])
    type2_gyro_scale = float(raw["type2_gyro_scale"])
    gyro_deg_to_rad = float(raw["gyro_deg_to_rad"])

    extensions = raw["input_extensions"]
    if not isinstance(extensions, list) or not extensions:
        raise ValueError("input_extensions must be a non-empty array")

    normalized_extensions = tuple(
        ext if str(ext).startswith(".") else f".{ext}" for ext in map(str, extensions)
    )

    return ParserConfig(
        conversion_type=conversion_type,
        before_dir=before_dir,
        after_dir=after_dir,
        overwrite_existing=overwrite_existing,
        recursive_scan=recursive_scan,
        input_extensions=normalized_extensions,
        type1_acc_scale=type1_acc_scale,
        type1_gyro_scale=type1_gyro_scale,
        type2_acc_scale=type2_acc_scale,
        type2_gyro_scale=type2_gyro_scale,
        gyro_deg_to_rad=gyro_deg_to_rad,
    )


def resolve_config_path(config_value: str | None) -> Path:
    """优先使用命令行传入的配置路径，否则回退到默认配置文件。"""
    return Path(config_value).resolve() if config_value else DEFAULT_CONFIG_PATH.resolve()


def resolve_data_dir(path_value: str, config_path: Path) -> Path:
    """将相对数据路径解析为相对于配置文件所在目录的绝对路径。"""
    path = Path(path_value)
    if path.is_absolute():
        return path
    return (config_path.parent / path).resolve()


def build_allowed_extension_set(allowed_extensions: tuple[str, ...]) -> frozenset[str]:
    """扩展名统一转小写，减少后续重复判断的开销。"""
    return frozenset(ext.lower() for ext in allowed_extensions)


def is_supported_input_file(file_path: Path, allowed_extensions: frozenset[str]) -> bool:
    return file_path.suffix.lower() in allowed_extensions


def iter_source_files(before_root: Path, recursive_scan: bool) -> Iterable[Path]:
    """根据是否递归扫描，产出候选输入文件。"""
    if recursive_scan:
        return (path for path in before_root.rglob("*") if path.is_file())
    return (path for path in before_root.iterdir() if path.is_file())


def scan_source_files(
    before_root: Path,
    after_root: Path,
    output_type: str,
    allowed_extensions: tuple[str, ...],
    recursive_scan: bool,
    overwrite_existing: bool,
) -> tuple[list[Path], list[Path]]:
    """单次扫描同时找出待处理文件和不支持的文件，避免重复遍历目录树。"""
    pending_files: list[Path] = []
    unsupported_files: list[Path] = []
    normalized_extensions = build_allowed_extension_set(allowed_extensions)

    for file_path in sorted(iter_source_files(before_root, recursive_scan)):
        if file_path.name.startswith("."):
            continue
        if not is_supported_input_file(file_path, normalized_extensions):
            unsupported_files.append(file_path)
            continue

        expected_output = build_output_path(before_root, after_root, file_path, output_type)
        if overwrite_existing or not expected_output.exists():
            pending_files.append(file_path)

    return pending_files, unsupported_files


def convert_file(
    parser: IMUDataParser,
    source_path: Path,
    before_root: Path,
    after_root: Path,
    output_type: str,
) -> Optional[Path]:
    """转换单个文件；如果成功写出结果则返回输出路径。"""
    raw_data = parser.ReadFile(source_path)
    if not raw_data:
        print(f"Skipped {source_path.name}: no valid IMU records.")
        return None

    if output_type == "1":
        output = parser.OriginalToType1(raw_data)
    elif output_type == "2":
        output = parser.OriginalToType2(raw_data)
    else:
        output = raw_data

    output_path = build_output_path(before_root, after_root, source_path, output_type)
    return write_csv(output_path, output)


def main() -> None:
    """命令行入口：加载配置、扫描待处理文件并执行转换。"""
    parser = argparse.ArgumentParser(
        description="Convert pending IMU files according to a JSON config."
    )
    parser.add_argument(
        "--config",
        help=f"Path to config JSON. Defaults to {DEFAULT_CONFIG_PATH.name}.",
    )
    args = parser.parse_args()

    config_path = resolve_config_path(args.config)
    config = load_config(config_path)

    before_dir = resolve_data_dir(config.before_dir, config_path)
    after_dir = resolve_data_dir(config.after_dir, config_path)
    ensure_data_directories(before_dir, after_dir)

    # 先扫描待处理文件；如果目录里没有可转换内容，就直接快速退出。
    pending_files, unsupported_files = scan_source_files(
        before_dir,
        after_dir,
        config.conversion_type,
        config.input_extensions,
        config.recursive_scan,
        config.overwrite_existing,
    )
    if not pending_files:
        print(f"No pending files found in {before_dir}.")
        if unsupported_files:
            print(
                "Unsupported input files were ignored: "
                + ", ".join(str(path.name) for path in unsupported_files[:10])
            )
        print(f"Converted files are stored in {after_dir}.")
        return

    imu_parser = IMUDataParser(config)
    converted_count = 0

    for source_path in pending_files:
        # 逐个文件处理，避免单个异常文件影响整批转换。
        written_path = convert_file(
            imu_parser,
            source_path,
            before_dir,
            after_dir,
            config.conversion_type,
        )
        if written_path is None:
            continue

        converted_count += 1
        print(f"Converted: {source_path} -> {written_path}")

    print(f"pending_files={len(pending_files)}")
    print(f"converted_files={converted_count}")
    print(f"conversion_type={config.conversion_type}")
    print(f"type1_acc_scale={config.type1_acc_scale}")
    print(f"type1_gyro_scale={config.type1_gyro_scale}")
    print(f"type2_acc_scale={config.type2_acc_scale}")
    print(f"type2_gyro_scale={config.type2_gyro_scale}")
    print(f"gyro_deg_to_rad={config.gyro_deg_to_rad}")
    print(f"after_dir={after_dir}")


if __name__ == "__main__":
    main()
