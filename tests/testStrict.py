# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import pathlib
from unittest.mock import patch

import usdex.core
import usdex.test
from pxr import Usd

import urdf_usd_converter
from tests.util.ConverterTestCase import ConverterTestCase
from urdf_usd_converter._impl.cli import run


class TestStrict(ConverterTestCase):

    def _write_urdf(self, xml: str, filename: str = "robot.urdf") -> pathlib.Path:
        urdf_path = pathlib.Path(self.tmpDir()) / filename
        urdf_path.write_text(xml, encoding="utf-8")
        return urdf_path

    def test_missing_limit_on_revolute_joint(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <link name="arm">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
  </joint>
</robot>
""")
        out_default = pathlib.Path(self.tmpDir()) / "default"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning):
            asset_path = urdf_usd_converter.Converter().convert(str(urdf), str(out_default))
        self.assertIsValidUsd(Usd.Stage.Open(asset_path.path))

        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with self.assertRaisesRegex(ValueError, "Limit is required for revolute and prismatic joints"):
            urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))
        self.assertFalse(out_strict.exists())

    def test_missing_effort_and_velocity_on_limit_urdf_10(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <link name="arm">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <joint name="j1" type="prismatic">
    <parent link="base"/>
    <child link="arm"/>
    <limit lower="-1.0" upper="1.0"/>
  </joint>
</robot>
""")
        out_default = pathlib.Path(self.tmpDir()) / "default"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning):
            asset_path = urdf_usd_converter.Converter().convert(str(urdf), str(out_default))
        self.assertIsValidUsd(Usd.Stage.Open(asset_path.path))

        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with self.assertRaises(ValueError) as ctx:
            urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))
        message = str(ctx.exception)
        self.assertIn("Effort is required", message)
        self.assertIn("Velocity is required", message)

    def test_zero_velocity_is_allowed_under_strict(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <link name="arm">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
    <limit lower="-1.0" upper="1.0" effort="10.0" velocity="0"/>
  </joint>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning):
            asset_path = urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))
        self.assertIsValidUsd(Usd.Stage.Open(asset_path.path))

    def test_omitted_effort_and_velocity_allowed_in_urdf_12_under_strict(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot" version="1.2">
  <link name="base">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <link name="arm">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
    <limit lower="-1.0" upper="1.0"/>
  </joint>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning):
            asset_path = urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))
        self.assertIsValidUsd(Usd.Stage.Open(asset_path.path))

    def test_parser_warnings_fail_under_strict_and_collect_all_errors(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot" version="9.9">
  <link name="base">
    <visual>
      <origin quat_xyzw="0 0 0 1"/>
      <geometry/>
      <material name="missing_mat"/>
    </visual>
    <collision>
      <geometry><mesh/></geometry>
    </collision>
  </link>
  <link name="arm">
    <visual>
      <geometry><box size="1 1 1"/></geometry>
    </visual>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
    <limit lower="-1.0" upper="1.0" acceleration="2.0"/>
    <safety_controller soft_lower_limit="-0.5"/>
  </joint>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning), self.assertRaises(ValueError) as ctx:
            urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))

        message = str(ctx.exception)
        self.assertIn('Unsupported version "9.9"', message)
        self.assertIn("Filename is required", message)
        self.assertIn("k_velocity is required", message)
        self.assertIn("Material name 'missing_mat' not found", message)
        self.assertIn("Geometry must have one of the following", message)
        self.assertIn("Effort is required", message)
        self.assertIn("Velocity is required", message)
        self.assertIn("capsule and quat_xyzw are unavailable", message)
        self.assertIn('Joint "j1" ignores acceleration', message)
        self.assertIn("Link 'arm' has no collision or positive-mass inertial", message)
        self.assertFalse(out_strict.exists())

    def test_cli_strict_fails_on_spec_violation(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <link name="arm">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
    <limit lower="-1.0" upper="1.0"/>
  </joint>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "cli_strict"
        with patch("sys.argv", ["urdf_usd_converter", str(urdf), str(out_strict), "--strict"]):
            self.assertEqual(run(), 1)

    def test_missing_required_attributes_on_sphere_and_cylinder(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <visual>
      <geometry><sphere/></geometry>
    </visual>
    <collision>
      <geometry><cylinder/></geometry>
    </collision>
  </link>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with (
            usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning),
            self.assertRaises(ValueError) as ctx,
        ):
            urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))

        message = str(ctx.exception)
        self.assertIn("sphere: Radius is required", message)
        self.assertIn("cylinder: Radius is required", message)
        self.assertIn("cylinder: Length is required", message)
        self.assertFalse(out_strict.exists())

    def test_missing_required_geometry_on_visual_and_collision(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <visual/>
    <collision/>
  </link>
</robot>
""")
        out_default = pathlib.Path(self.tmpDir()) / "default"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning):
            asset_path = urdf_usd_converter.Converter().convert(str(urdf), str(out_default))
        self.assertIsValidUsd(Usd.Stage.Open(asset_path.path))

        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with (
            usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning),
            self.assertRaises(ValueError) as ctx,
        ):
            urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))

        message = str(ctx.exception)
        self.assertIn("visual: Geometry is required", message)
        self.assertIn("collision: Geometry is required", message)
        self.assertFalse(out_strict.exists())

    def test_optional_xsd_defaults_allowed_under_strict(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <inertial>
      <mass/>
      <inertia/>
    </inertial>
    <visual>
      <geometry><box/></geometry>
      <material>
        <color/>
        <texture/>
      </material>
    </visual>
    <collision>
      <geometry><box/></geometry>
    </collision>
  </link>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning):
            asset_path = urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))
        self.assertTrue(pathlib.Path(asset_path.path).exists())

    def test_invalid_geometry_type_and_misplaced_reserved_tag_fail_under_strict(self):
        urdf = self._write_urdf("""<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base">
    <visual>
      <geometry><cone radius="1.0"/></geometry>
    </visual>
    <limit lower="-1.0" upper="1.0" effort="1.0" velocity="1.0"/>
  </link>
</robot>
""")
        out_strict = pathlib.Path(self.tmpDir()) / "strict"
        with (
            usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning),
            self.assertRaises(ValueError) as ctx,
        ):
            urdf_usd_converter.Converter(strict=True).convert(str(urdf), str(out_strict))

        message = str(ctx.exception)
        self.assertIn("cone: Invalid geometry type", message)
        self.assertIn("limit: Invalid element type. This uses a reserved tag, but in the wrong place", message)
        self.assertFalse(out_strict.exists())
