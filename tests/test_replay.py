# 用合成的坐标和旧格式遥测检查轨迹转换，这些投影测试不需要生成 HTML。
import unittest

from landing.replay import POSITION_COLUMNS, local_trajectory


# 检查有三维坐标和只有高度的日志分别如何转换为回放轨迹。
class ReplayTrajectoryTests(unittest.TestCase):
    def test_body_fixed_samples_are_projected_from_the_first_position(self):
        # 用字符串构造坐标列，与从 CSV 读到的数据格式一致。
        def sample(x, y, z):
            return dict(zip(POSITION_COLUMNS, map(str, (x, y, z))))

        # 原点位于赤道东经 90°，该处的北、东、上分别对应 +Y、−X、+Z。
        points, has_position = local_trajectory([
            {}, sample(0, 0, 600000), sample(-40, 20, 600300), {},
        ])
        # 首个有效点成为原点，缺坐标的首尾样本应在原索引处保留空点。
        self.assertTrue(has_position)
        self.assertEqual(points[0], (None, None, None))
        self.assertEqual(points[1], (0.0, 0.0, 0.0))
        # 在原点的坐标系下，第二个有效点向东 40 米、向北 20 米、向上 300 米。
        for value, expected in zip(points[2], (40.0, 20.0, 300.0)):
            self.assertAlmostEqual(value, expected)
        self.assertEqual(points[3], (None, None, None))

    def test_old_logs_use_recorded_height_on_the_vertical_axis(self):
        # 旧日志只有离地高度时，东西和南北坐标为零，竖直坐标保留记录的高度。
        # 没有有效三维坐标时保留各样本高度，回放利用标记值识别这种旧格式。
        points, has_position = local_trajectory([{"height_m": "30"}, {"height_m": "0"}])
        self.assertFalse(has_position)
        self.assertEqual(points, [(0.0, 0.0, 30.0), (0.0, 0.0, 0.0)])
