import unittest

from pi_arm_tasks.execution.python_program import Script


class PythonTests(unittest.TestCase):
    def preview(self, source):
        def check(kind, p):
            if kind == "motor_move" and abs(p["target_angle"]) > 60:
                raise ValueError("超过关节范围")
        script = Script(dict(name="测试", kind="python", source=source))
        return script.preview({("angle", 1): 5}, check)

    def test_sweep_and_function(self):
        rows = self.preview("""step = 2
def cycle(axis, n):
    if 1 <= n <= 3 and axis == 1:
        arm.sweep(joint=axis, step=step, count=n, speed=2, dwell=1)
    return round(arm.angle(axis), 1)
for i in range(2):
    print("角度", cycle(1, n=2))
""")
        self.assertEqual([r["preview_deg"] for r in rows if "preview_deg" in r], [7, 9, 7, 5] * 2)
        self.assertEqual([r["text"] for r in rows if "text" in r], ["角度 5", "角度 5"])
        self.assertEqual(sum(r.get("seconds", 0) for r in rows), 8)

    def test_movej_and_arithmetic(self):
        rows = self.preview("""x = 0
for i in range(5, 0, -2):
    x += i
arm.movej([0, 0, x, 0, 0, 0], speed=3)
print(max(1, abs(-arm.angle(3))))
""")
        self.assertEqual(rows[1]["text"], "9")

    def test_rejected_syntax_data_and_resource_limits(self):
        for source in ["import os", "while True: pass", "if False:\n    open('x')",
                       "arm.angle.__call__(1)", "a = arm", "arm.wait(seconds=0, seconds=1)",
                       "def f():\n    f()\nf()", "for i in range(2001): pass", "print('x' * 1000000)",
                       "for i in range(100):\n    for j in range(300): pass",
                       "arm.wait(1e400)", "arm.sweep(1, 2, 1100)", "arm.move_absolute(7, 0)",
                       "arm.move_relative(1, 0)", "arm.move_relative(1, 1, speed=999)",
                       "arm.wait(-1)", "print(arm.current(1))", "arm.movej([0, 0])",
                       "arm.move_absolute(1, 999)", "arm.sweep(1, 2, 30)",
                       "arm.wait(0)\narm.move_relative(1, unknown)", "if : pass"]:
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, "第 [12] 行"):
                self.preview(source)

    def test_no_mixed_drafts(self):
        with self.assertRaises(ValueError):
            Script(dict(name="测试", kind="python", source="arm.wait(1)", steps=[dict(type="wait", seconds=2)]))
