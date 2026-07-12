#!/usr/bin/env python3
"""PyQt5 front-end for OpenFlex LeRobot dataset schema conversion."""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path
from typing import Any

import yaml
from PyQt5.QtCore import QProcess, Qt
from PyQt5.QtGui import QFont, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPushButton,
    QRadioButton,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


OPENFLEX_VLA_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = OPENFLEX_VLA_DIR.parents[1]
CONVERTER = OPENFLEX_VLA_DIR / "lerobot_scripts" / "convert_dataset_action_to_future_odom.py"
DEFAULT_SCHEMA = OPENFLEX_VLA_DIR / "config" / "schemas" / "chassis_lio_act_vel.yaml"
GENERATED_SCHEMA = OPENFLEX_VLA_DIR / "config" / "schemas" / "gui_dataset_convert.yaml"
DEFAULT_DATASET_ROOT = Path.home() / ".cache" / "huggingface" / "lerobot" / "local"


def _load_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return data if isinstance(data, dict) else {}


def _get(data: dict[str, Any], path: tuple[str, ...], default: Any = None) -> Any:
    value: Any = data
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return value


def _checked(fields: dict[str, QCheckBox], name: str) -> bool:
    return bool(fields[name].isChecked())


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("OpenFlex 数据集转换上位机")
        self.setMinimumSize(980, 760)
        self._proc: QProcess | None = None
        self._default_schema = _load_yaml(DEFAULT_SCHEMA)

        self.obs_chassis_enable: dict[str, QCheckBox] = {}
        self.obs_chassis_fields: dict[tuple[str, str], QCheckBox] = {}
        self.action_chassis_enable: dict[str, QCheckBox] = {}
        self.action_chassis_fields: dict[tuple[str, str], QCheckBox] = {}
        self.camera_enable: dict[str, QCheckBox] = {}
        self.camera_rgb: dict[str, QCheckBox] = {}
        self.camera_depth: dict[str, QCheckBox] = {}

        self._build_ui()
        self._load_schema_to_controls(self._default_schema)

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        title = QLabel("OpenFlex LeRobot 数据集转换")
        title.setFont(QFont("Sans", 18, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        root.addWidget(title)

        tabs = QTabWidget()
        root.addWidget(tabs, 1)

        tabs.addTab(self._build_dataset_tab(), "数据集")
        tabs.addTab(self._build_observation_tab(), "Observation")
        tabs.addTab(self._build_action_tab(), "Action")
        tabs.addTab(self._build_log_tab(), "日志")

        controls = QHBoxLayout()
        self.btn_check = QPushButton("检查配置")
        self.btn_check.setMinimumHeight(42)
        self.btn_check.clicked.connect(lambda: self._start_conversion(dry_run=True))
        self.btn_convert = QPushButton("开始转换")
        self.btn_convert.setMinimumHeight(42)
        self.btn_convert.clicked.connect(lambda: self._start_conversion(dry_run=False))
        self.btn_stop = QPushButton("停止")
        self.btn_stop.setMinimumHeight(42)
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self._stop_process)
        controls.addWidget(self.btn_check)
        controls.addWidget(self.btn_convert)
        controls.addWidget(self.btn_stop)
        root.addLayout(controls)

    def _build_dataset_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)

        paths = QGroupBox("路径")
        form = QFormLayout(paths)
        self.dataset_edit = QLineEdit(str(DEFAULT_DATASET_ROOT))
        self.output_edit = QLineEdit("")
        self.existing_schema_edit = QLineEdit(str(DEFAULT_SCHEMA))
        self.generated_schema_edit = QLineEdit(str(GENERATED_SCHEMA))

        form.addRow("输入数据集", self._path_row(self.dataset_edit, self._browse_dataset))
        form.addRow("输出数据集", self._path_row(self.output_edit, self._browse_output))
        form.addRow("已有 schema", self._path_row(self.existing_schema_edit, self._browse_schema_file))
        form.addRow("生成 schema 保存到", self._path_row(self.generated_schema_edit, self._browse_generated_schema))
        layout.addWidget(paths)

        schema_mode = QGroupBox("Schema 来源")
        mode_layout = QVBoxLayout(schema_mode)
        self.radio_generated = QRadioButton("使用界面勾选生成 schema")
        self.radio_existing = QRadioButton("使用已有 schema YAML")
        self.radio_generated.setChecked(True)
        self.radio_existing.toggled.connect(self._on_schema_mode_changed)
        mode_layout.addWidget(self.radio_generated)
        mode_layout.addWidget(self.radio_existing)
        layout.addWidget(schema_mode)

        options = QGroupBox("转换选项")
        opt_layout = QFormLayout(options)
        self.allow_missing_check = QCheckBox("缺失字段用 0.0 补齐")
        self.overwrite_check = QCheckBox("覆盖已存在输出目录")
        self.no_backup_check = QCheckBox("原地转换时不备份")
        self.base_dt_edit = QLineEdit("")
        self.base_dt_edit.setPlaceholderText("留空自动推断；旧 pose/path 常用 0.2")
        opt_layout.addRow("", self.allow_missing_check)
        opt_layout.addRow("", self.overwrite_check)
        opt_layout.addRow("", self.no_backup_check)
        opt_layout.addRow("底盘速度反推 dt", self.base_dt_edit)
        layout.addWidget(options)

        topics = QGroupBox("ROS 话题")
        topic_form = QFormLayout(topics)
        self.lio_topic_edit = QLineEdit("/fastlio2/lio_odom")
        self.fk_topic_edit = QLineEdit("/odom")
        self.imu_topic_edit = QLineEdit("/livox/imu")
        self.cmd_vel_source_edit = QLineEdit("/cmd_vel")
        self.cmd_vel_command_edit = QLineEdit("/cmd_vel")
        topic_form.addRow("LIO odom", self.lio_topic_edit)
        topic_form.addRow("FK odom", self.fk_topic_edit)
        topic_form.addRow("IMU", self.imu_topic_edit)
        topic_form.addRow("Action source", self.cmd_vel_source_edit)
        topic_form.addRow("Action command", self.cmd_vel_command_edit)
        layout.addWidget(topics)

        layout.addStretch(1)
        return tab

    def _path_row(self, edit: QLineEdit, callback) -> QWidget:
        row = QWidget()
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        button = QPushButton("选择")
        button.clicked.connect(callback)
        layout.addWidget(edit, 1)
        layout.addWidget(button)
        return row

    def _build_observation_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)

        scalar = QHBoxLayout()
        scalar.addWidget(self._build_body_obs_group())
        scalar.addWidget(self._build_robot_obs_group())
        layout.addLayout(scalar)
        layout.addWidget(self._build_camera_group())
        layout.addStretch(1)
        return tab

    def _build_body_obs_group(self) -> QWidget:
        group = QGroupBox("底盘 Observation")
        layout = QVBoxLayout(group)
        self._add_chassis_obs_block(layout, "lio_pose", "LIO 位姿", ("x", "y", "theta"))
        self._add_chassis_obs_block(layout, "lio_velocity", "LIO 速度", ("vx", "vy", "wz"))
        self._add_chassis_obs_block(layout, "map_pose", "Map 位姿", ("x", "y", "theta"))
        self._add_chassis_obs_block(layout, "fk_velocity", "FK 速度", ("vx", "vy", "wz"))
        self._add_chassis_obs_block(
            layout,
            "imu",
            "IMU",
            (
                "angular_vel_x",
                "angular_vel_y",
                "angular_vel_z",
                "linear_acc_x",
                "linear_acc_y",
                "linear_acc_z",
            ),
        )
        return group

    def _add_chassis_obs_block(self, layout: QVBoxLayout, key: str, title: str, fields: tuple[str, ...]) -> None:
        enabled = QCheckBox(title)
        self.obs_chassis_enable[key] = enabled
        layout.addWidget(enabled)
        grid = QGridLayout()
        for idx, field in enumerate(fields):
            cb = QCheckBox(field)
            self.obs_chassis_fields[(key, field)] = cb
            grid.addWidget(cb, idx // 3, idx % 3)
        layout.addLayout(grid)

    def _build_robot_obs_group(self) -> QWidget:
        group = QGroupBox("本体 Observation")
        layout = QVBoxLayout(group)
        self.obs_left_arm_check = QCheckBox("左臂关节位置")
        self.obs_right_arm_check = QCheckBox("右臂关节位置")
        self.obs_head_check = QCheckBox("头部关节位置")
        self.obs_lift_pos_check = QCheckBox("升降台位置")
        self.obs_lift_vel_check = QCheckBox("升降台速度")
        layout.addWidget(self.obs_left_arm_check)
        layout.addWidget(self.obs_right_arm_check)
        layout.addWidget(self.obs_head_check)
        layout.addWidget(self.obs_lift_pos_check)
        layout.addWidget(self.obs_lift_vel_check)
        return group

    def _build_camera_group(self) -> QWidget:
        group = QGroupBox("相机 Observation")
        grid = QGridLayout(group)
        grid.addWidget(QLabel("相机"), 0, 0)
        grid.addWidget(QLabel("启用"), 0, 1)
        grid.addWidget(QLabel("RGB"), 0, 2)
        grid.addWidget(QLabel("Depth"), 0, 3)
        for row, key in enumerate(("right_wrist", "left_wrist", "head", "base"), start=1):
            self.camera_enable[key] = QCheckBox()
            self.camera_rgb[key] = QCheckBox()
            self.camera_depth[key] = QCheckBox()
            grid.addWidget(QLabel(key), row, 0)
            grid.addWidget(self.camera_enable[key], row, 1)
            grid.addWidget(self.camera_rgb[key], row, 2)
            grid.addWidget(self.camera_depth[key], row, 3)
        return group

    def _build_action_tab(self) -> QWidget:
        tab = QWidget()
        layout = QHBoxLayout(tab)
        layout.addWidget(self._build_robot_action_group())
        layout.addWidget(self._build_chassis_action_group())
        return tab

    def _build_robot_action_group(self) -> QWidget:
        group = QGroupBox("本体 Action")
        layout = QVBoxLayout(group)
        self.action_left_arm_check = QCheckBox("左臂关节位置")
        self.action_right_arm_check = QCheckBox("右臂关节位置")
        self.action_head_check = QCheckBox("头部关节位置")
        self.action_lift_vel_check = QCheckBox("升降台速度")
        layout.addWidget(self.action_left_arm_check)
        layout.addWidget(self.action_right_arm_check)
        layout.addWidget(self.action_head_check)
        layout.addWidget(self.action_lift_vel_check)
        layout.addStretch(1)
        return group

    def _build_chassis_action_group(self) -> QWidget:
        group = QGroupBox("底盘 Action")
        layout = QVBoxLayout(group)
        enabled = QCheckBox("速度动作 /cmd_vel")
        self.action_chassis_enable["velocity"] = enabled
        layout.addWidget(enabled)
        grid = QGridLayout()
        for idx, field in enumerate(("vx", "vy", "wz")):
            cb = QCheckBox(field)
            self.action_chassis_fields[("velocity", field)] = cb
            grid.addWidget(cb, 0, idx)
        layout.addLayout(grid)
        layout.addStretch(1)
        return group

    def _build_log_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setFont(QFont("Monospace", 9))
        layout.addWidget(self.log_view, 1)
        clear = QPushButton("清空日志")
        clear.clicked.connect(self.log_view.clear)
        layout.addWidget(clear)
        return tab

    def _load_schema_to_controls(self, schema: dict[str, Any]) -> None:
        self._set_schema_checkbox(
            self.obs_chassis_enable,
            self.obs_chassis_fields,
            schema,
            ("observations", "chassis"),
        )
        self._set_schema_checkbox(
            self.action_chassis_enable,
            self.action_chassis_fields,
            schema,
            ("actions", "chassis"),
        )

        self.obs_left_arm_check.setChecked(bool(_get(schema, ("observations", "arms", "left", "enabled"), True)))
        self.obs_right_arm_check.setChecked(bool(_get(schema, ("observations", "arms", "right", "enabled"), True)))
        self.obs_head_check.setChecked(bool(_get(schema, ("observations", "head", "enabled"), False)))
        self.obs_lift_pos_check.setChecked(bool(_get(schema, ("observations", "lift", "position"), False)))
        self.obs_lift_vel_check.setChecked(bool(_get(schema, ("observations", "lift", "velocity"), False)))

        self.action_left_arm_check.setChecked(bool(_get(schema, ("actions", "arms", "left", "enabled"), True)))
        self.action_right_arm_check.setChecked(bool(_get(schema, ("actions", "arms", "right", "enabled"), True)))
        self.action_head_check.setChecked(bool(_get(schema, ("actions", "head", "enabled"), False)))
        self.action_lift_vel_check.setChecked(bool(_get(schema, ("actions", "lift", "velocity"), False)))

        for key in self.camera_enable:
            self.camera_enable[key].setChecked(bool(_get(schema, ("observations", "cameras", key, "enabled"), False)))
            self.camera_rgb[key].setChecked(bool(_get(schema, ("observations", "cameras", key, "rgb"), True)))
            self.camera_depth[key].setChecked(bool(_get(schema, ("observations", "cameras", key, "depth"), False)))

        self.lio_topic_edit.setText(str(_get(schema, ("observations", "chassis", "lio_velocity", "topic"), "/fastlio2/lio_odom")))
        self.fk_topic_edit.setText(str(_get(schema, ("observations", "chassis", "fk_velocity", "topic"), "/odom")))
        self.imu_topic_edit.setText(str(_get(schema, ("observations", "chassis", "imu", "topic"), "/livox/imu")))
        self.cmd_vel_source_edit.setText(str(_get(schema, ("actions", "chassis", "velocity", "source_topic"), "/cmd_vel")))
        self.cmd_vel_command_edit.setText(str(_get(schema, ("actions", "chassis", "velocity", "command_topic"), "/cmd_vel")))

    def _set_schema_checkbox(
        self,
        groups: dict[str, QCheckBox],
        fields: dict[tuple[str, str], QCheckBox],
        schema: dict[str, Any],
        base_path: tuple[str, ...],
    ) -> None:
        for key, cb in groups.items():
            cb.setChecked(bool(_get(schema, base_path + (key, "enabled"), False)))
        for (group_key, field), cb in fields.items():
            cb.setChecked(bool(_get(schema, base_path + (group_key, "fields", field), False)))

    def _build_schema_from_controls(self) -> dict[str, Any]:
        cameras = {}
        default_cameras = _get(self._default_schema, ("observations", "cameras"), {})
        for key in self.camera_enable:
            base_cfg = dict(default_cameras.get(key, {})) if isinstance(default_cameras, dict) else {}
            base_cfg.update(
                {
                    "enabled": self.camera_enable[key].isChecked(),
                    "rgb": self.camera_rgb[key].isChecked(),
                    "depth": self.camera_depth[key].isChecked(),
                }
            )
            cameras[key] = base_cfg

        return {
            "schema_name": "gui_dataset_convert",
            "version": 1,
            "observations": {
                "chassis": {
                    "lio_pose": {
                        "enabled": _checked(self.obs_chassis_enable, "lio_pose"),
                        "topic": self.lio_topic_edit.text().strip() or "/fastlio2/lio_odom",
                        "relative": "episode",
                        "fields": self._fields("obs", "lio_pose", ("x", "y", "theta")),
                    },
                    "lio_velocity": {
                        "enabled": _checked(self.obs_chassis_enable, "lio_velocity"),
                        "topic": self.lio_topic_edit.text().strip() or "/fastlio2/lio_odom",
                        "fields": self._fields("obs", "lio_velocity", ("vx", "vy", "wz")),
                    },
                    "map_pose": {
                        "enabled": _checked(self.obs_chassis_enable, "map_pose"),
                        "source": "tf",
                        "map_frame": "map",
                        "base_frame": "base_link",
                        "fields": self._fields("obs", "map_pose", ("x", "y", "theta")),
                    },
                    "fk_velocity": {
                        "enabled": _checked(self.obs_chassis_enable, "fk_velocity"),
                        "topic": self.fk_topic_edit.text().strip() or "/odom",
                        "fields": self._fields("obs", "fk_velocity", ("vx", "vy", "wz")),
                    },
                    "imu": {
                        "enabled": _checked(self.obs_chassis_enable, "imu"),
                        "topic": self.imu_topic_edit.text().strip() or "/livox/imu",
                        "fields": self._fields(
                            "obs",
                            "imu",
                            (
                                "angular_vel_x",
                                "angular_vel_y",
                                "angular_vel_z",
                                "linear_acc_x",
                                "linear_acc_y",
                                "linear_acc_z",
                            ),
                        ),
                    },
                },
                "arms": {
                    "left": {"enabled": self.obs_left_arm_check.isChecked(), "positions": True},
                    "right": {"enabled": self.obs_right_arm_check.isChecked(), "positions": True},
                },
                "head": {"enabled": self.obs_head_check.isChecked(), "positions": True},
                "lift": {
                    "enabled": self.obs_lift_pos_check.isChecked() or self.obs_lift_vel_check.isChecked(),
                    "position": self.obs_lift_pos_check.isChecked(),
                    "velocity": self.obs_lift_vel_check.isChecked(),
                },
                "cameras": cameras,
            },
            "actions": {
                "chassis": {
                    "velocity": {
                        "enabled": _checked(self.action_chassis_enable, "velocity"),
                        "source_topic": self.cmd_vel_source_edit.text().strip() or "/cmd_vel",
                        "command_topic": self.cmd_vel_command_edit.text().strip() or "/cmd_vel",
                        "fields": self._fields("action", "velocity", ("vx", "vy", "wz")),
                    }
                },
                "arms": {
                    "left": {"enabled": self.action_left_arm_check.isChecked(), "positions": True},
                    "right": {"enabled": self.action_right_arm_check.isChecked(), "positions": True},
                },
                "head": {"enabled": self.action_head_check.isChecked(), "positions": True},
                "lift": {"enabled": self.action_lift_vel_check.isChecked(), "velocity": True},
            },
        }

    def _fields(self, kind: str, group: str, names: tuple[str, ...]) -> dict[str, bool]:
        if kind == "obs":
            source = self.obs_chassis_fields
        else:
            source = self.action_chassis_fields
        return {name: bool(source[(group, name)].isChecked()) for name in names}

    def _browse_dataset(self) -> None:
        path = QFileDialog.getExistingDirectory(self, "选择输入数据集", self.dataset_edit.text())
        if path:
            self.dataset_edit.setText(path)
            if not self.output_edit.text().strip():
                self.output_edit.setText(path.rstrip("/") + "_schema")

    def _browse_output(self) -> None:
        start = self.output_edit.text().strip() or str(DEFAULT_DATASET_ROOT)
        path = QFileDialog.getExistingDirectory(self, "选择输出数据集目录", start)
        if path:
            self.output_edit.setText(path)

    def _browse_schema_file(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 schema YAML",
            str(DEFAULT_SCHEMA.parent),
            "YAML files (*.yaml *.yml);;All files (*)",
        )
        if path:
            self.existing_schema_edit.setText(path)
            self._load_schema_to_controls(_load_yaml(Path(path)))

    def _browse_generated_schema(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self,
            "保存生成 schema",
            self.generated_schema_edit.text(),
            "YAML files (*.yaml *.yml);;All files (*)",
        )
        if path:
            self.generated_schema_edit.setText(path)

    def _on_schema_mode_changed(self) -> None:
        self.existing_schema_edit.setEnabled(self.radio_existing.isChecked())
        self.generated_schema_edit.setEnabled(self.radio_generated.isChecked())

    def _save_generated_schema(self) -> Path:
        path = Path(self.generated_schema_edit.text().strip()).expanduser()
        if not path.is_absolute():
            path = WORKSPACE_ROOT / path
        path.parent.mkdir(parents=True, exist_ok=True)
        schema = self._build_schema_from_controls()
        with path.open("w", encoding="utf-8") as f:
            yaml.safe_dump(schema, f, sort_keys=False, allow_unicode=False)
        self._log(f"generated schema: {path}")
        return path.resolve()

    def _selected_schema_path(self) -> Path:
        if self.radio_existing.isChecked():
            return Path(self.existing_schema_edit.text().strip()).expanduser().resolve()
        return self._save_generated_schema()

    def _start_conversion(self, *, dry_run: bool) -> None:
        if self._proc is not None:
            self._log("已有转换进程正在运行")
            return

        dataset = self.dataset_edit.text().strip()
        if not dataset:
            self._log("error: 请选择输入数据集")
            return

        try:
            schema_path = self._selected_schema_path()
        except Exception as exc:
            self._log(f"error: 生成 schema 失败: {exc}")
            return

        args = [
            str(CONVERTER),
            "--dataset",
            dataset,
            "--schema-config",
            str(schema_path),
        ]
        output = self.output_edit.text().strip()
        if output:
            args.extend(["--output-dataset", output])
        if self.allow_missing_check.isChecked():
            args.append("--allow-missing")
        if self.overwrite_check.isChecked():
            args.append("--overwrite-output")
        if self.no_backup_check.isChecked():
            args.append("--no-backup")
        base_dt = self.base_dt_edit.text().strip()
        if base_dt:
            args.extend(["--base-trajectory-dt", base_dt])
        if dry_run:
            args.append("--dry-run")

        self._proc = QProcess(self)
        self._proc.setWorkingDirectory(str(WORKSPACE_ROOT))
        env = self._proc.processEnvironment()
        env.insert("PYTHONUNBUFFERED", "1")
        self._proc.setProcessEnvironment(env)
        self._proc.readyReadStandardOutput.connect(self._read_stdout)
        self._proc.readyReadStandardError.connect(self._read_stderr)
        self._proc.finished.connect(self._process_finished)

        self._set_running(True)
        self._log("=" * 80)
        self._log(time.strftime("%Y-%m-%d %H:%M:%S"))
        self._log("running: " + " ".join([sys.executable] + args))
        self._proc.start(sys.executable, args)

    def _read_stdout(self) -> None:
        if self._proc is None:
            return
        data = bytes(self._proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        if data:
            self._log(data.rstrip())

    def _read_stderr(self) -> None:
        if self._proc is None:
            return
        data = bytes(self._proc.readAllStandardError()).decode("utf-8", errors="replace")
        if data:
            self._log(data.rstrip())

    def _process_finished(self, exit_code: int, _status: QProcess.ExitStatus) -> None:
        self._log(f"process finished: exit_code={exit_code}")
        self._proc = None
        self._set_running(False)

    def _stop_process(self) -> None:
        if self._proc is not None:
            self._log("terminating process...")
            self._proc.terminate()

    def _set_running(self, running: bool) -> None:
        self.btn_check.setEnabled(not running)
        self.btn_convert.setEnabled(not running)
        self.btn_stop.setEnabled(running)

    def _log(self, text: str) -> None:
        self.log_view.append(text)
        self.log_view.moveCursor(QTextCursor.End)


def main() -> int:
    os.environ.setdefault("QT_AUTO_SCREEN_SCALE_FACTOR", "1")
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
