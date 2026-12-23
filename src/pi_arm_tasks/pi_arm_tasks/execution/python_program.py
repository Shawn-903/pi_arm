"""在线 Python 子集。只解释白名单语法，控制器只接收逐步校验的普通程序行。"""

import ast
import inspect
import math
import operator

from pi_arm_websocket.motion_limits import DEFAULT_ANGULAR_SPEED_DEG_S

from .plan import JOINT_STEPS, joint_command, joint_rows, number, validate_motion

MAX_SOURCE = 16384
MAX_ROWS = 2000
BINARY = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
          ast.Div: operator.truediv, ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod}
COMPARE = {ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt,
           ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge}
MATH = {"abs": abs, "min": min, "max": max, "round": round}
SENSORS = {"angle", "current", "torque"}
ALLOWED = {
    ast.Module, ast.Assign, ast.AugAssign, ast.Expr, ast.If, ast.For, ast.Pass,
    ast.FunctionDef, ast.Return, ast.arguments, ast.arg, ast.Call, ast.keyword,
    ast.Attribute, ast.Name, ast.Load, ast.Store, ast.Constant, ast.List, ast.Tuple,
    ast.BinOp, ast.UnaryOp, ast.USub, ast.UAdd, ast.Not, ast.BoolOp, ast.And, ast.Or,
    ast.Compare, *BINARY, *COMPARE,
}


def move_relative(joint, delta, speed=2, output_limit=DEFAULT_ANGULAR_SPEED_DEG_S):
    return dict(type="joint_relative", params=dict(
        joint_id=joint, delta=delta, max_speed=speed, output_speed_limit=output_limit))


def move_absolute(joint, angle, speed=2, output_limit=DEFAULT_ANGULAR_SPEED_DEG_S):
    return dict(type="joint_absolute", params=dict(
        joint_id=joint, target_angle=angle, max_speed=speed, output_speed_limit=output_limit))


def sweep(joint, step, count, speed=2, dwell=0, cycles=1, output_limit=DEFAULT_ANGULAR_SPEED_DEG_S):
    return dict(type="joint_sweep", params=dict(
        joint_id=joint, delta=step, count=count, max_speed=speed, dwell_s=dwell,
        cycles=cycles, output_speed_limit=output_limit))


def movej(target, speed=2, acc=5, output_limit=DEFAULT_ANGULAR_SPEED_DEG_S):
    params = dict(target=target, vel=speed, acc=acc, output_speed_limit=output_limit)
    validate_motion("movej", params)
    return dict(type="movej", params=params)


def wait(seconds):
    if number(seconds, "等待时间") < 0:
        raise ValueError("等待时间不能为负数")
    return dict(type="wait", seconds=seconds)


ACTIONS = {f.__name__: f for f in (move_relative, move_absolute, sweep, movej, wait)}
RESERVED = {"arm", "print", "range", *MATH}


def fail(node, message):
    raise ValueError(f"第 {getattr(node, 'lineno', 1)} 行 · {message}")


def numeric(value):
    if type(value) not in (int, float) or abs(value) > 1e15 or not math.isfinite(value):
        raise ValueError("需要绝对值不超过 10¹⁵ 的有限数字")
    return value


def signature(fn):
    return inspect.Signature(inspect.Parameter(arg.arg, inspect.Parameter.POSITIONAL_OR_KEYWORD)
                             for arg in fn.args.args)


class Script:
    def __init__(self, document):
        source = document.get("source")
        name = document.get("name")
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80:
            raise ValueError("程序名称应为 1–80 个字符")
        if document.get("steps", []) != [] or document.get("kind") != "python":
            raise ValueError("Python 脚本不能混入步骤程序")
        if not isinstance(source, str) or not source.strip() or len(source) > MAX_SOURCE:
            raise ValueError(f"脚本不能为空，最多 {MAX_SOURCE} 个字符")
        try:
            source.encode("utf-8")
            self.tree = ast.parse(source)
        except (SyntaxError, ValueError, RecursionError, OverflowError) as exc:
            fail(exc, f"语法错误 · {getattr(exc, 'msg', '请检查编码和表达式深度')}")
        if not self.tree.body:
            raise ValueError("脚本没有可执行内容")
        self.functions = {}
        self.locals = {}
        for fn in self.tree.body:
            if isinstance(fn, ast.FunctionDef):
                if fn.name.startswith("_") or fn.name in RESERVED or fn.name in self.functions:
                    fail(fn, "函数重名或名称保留")
                self.functions[fn.name] = fn
                self.locals[fn.name] = {n.id for n in ast.walk(fn)
                                        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
        self.nodes = 0
        self.dynamic = False
        self.check(self.tree)

    def check(self, node, parent=None, depth=0, in_function=False):
        self.nodes += 1
        if self.nodes > 1500 or depth > 32:
            fail(node, "脚本过长或嵌套过深")
        if type(node) not in ALLOWED:
            fail(node if hasattr(node, "lineno") else parent, f"不支持 {type(node).__name__}")
        if isinstance(node, ast.FunctionDef):
            a = node.args
            if (parent is not self.tree or node.decorator_list or node.returns or getattr(node, "type_params", [])
                    or a.posonlyargs or a.kwonlyargs or a.vararg or a.kwarg or a.defaults):
                fail(node, "仅支持顶层函数和普通形参")
            try:
                signature(node)
            except ValueError:
                fail(node, "函数形参重复")
            in_function = True
        elif isinstance(node, ast.Return) and not in_function:
            fail(node, "return 只能在函数内使用")
        elif isinstance(node, ast.For):
            it = node.iter
            if (not isinstance(node.target, ast.Name) or node.orelse or not isinstance(it, ast.Call)
                    or not isinstance(it.func, ast.Name) or it.func.id != "range"):
                fail(node, "循环请用 for i in range(...)")
        elif isinstance(node, (ast.Name, ast.arg)):
            key = node.id if isinstance(node, ast.Name) else node.arg
            if (key.startswith("_") or getattr(node, "annotation", None)
                    or (key in RESERVED | self.functions.keys() and not (
                        (isinstance(parent, ast.Call) and parent.func is node)
                        or (isinstance(parent, ast.Attribute) and key == "arm")))):
                fail(node, f"不能将 {key} 用作变量")
        elif isinstance(node, ast.Assign) and (len(node.targets) != 1 or not isinstance(node.targets[0], ast.Name)):
            fail(node, "一次只能给一个变量赋值")
        elif isinstance(node, ast.AugAssign) and not isinstance(node.target, ast.Name):
            fail(node, "赋值目标必须是变量名")
        elif isinstance(node, ast.Expr) and not isinstance(node.value, ast.Call):
            fail(node, "请调用函数或将计算结果赋给变量")
        elif isinstance(node, ast.Attribute):
            if (not isinstance(parent, ast.Call) or parent.func is not node
                    or not isinstance(node.value, ast.Name) or node.value.id != "arm"):
                fail(node, "仅支持直接调用 arm 接口")
        elif isinstance(node, ast.Call):
            self.check_call(node, parent)
        elif isinstance(node, ast.Constant):
            if type(node.value) not in (int, float, bool, str) or (
                    isinstance(node.value, str) and len(node.value) > 256):
                fail(node, "仅支持数字、布尔值和短文本")
        elif isinstance(node, (ast.List, ast.Tuple)) and len(node.elts) != 6:
            fail(node, "关节目标必须包含六个角度")
        for child in ast.iter_child_nodes(node):
            self.check(child, node, depth + 1, in_function)

    def check_call(self, node, parent):
        f = node.func
        keys = {kw.arg: kw.value for kw in node.keywords}
        if None in keys or len(keys) != len(node.keywords):
            fail(node, "不支持参数解包或重复关键字")
        try:
            if isinstance(f, ast.Attribute):
                if f.attr in ACTIONS:
                    if not isinstance(parent, ast.Expr):
                        fail(node, "运动和等待指令应独占一行")
                    inspect.signature(ACTIONS[f.attr]).bind(*node.args, **keys)
                elif f.attr in SENSORS:
                    self.dynamic = True
                    if len(node.args) != 1 or keys:
                        fail(node, "反馈接口需要一个编号，如 arm.angle(1)")
                else:
                    fail(node, f"不支持 arm.{f.attr}")
            elif isinstance(f, ast.Name) and f.id in self.functions:
                signature(self.functions[f.id]).bind(*node.args, **keys)
            elif isinstance(f, ast.Name) and f.id in MATH and not keys:
                if f.id in ("abs", "round"):
                    inspect.signature(MATH[f.id]).bind(*node.args)
                elif len(node.args) < 2:
                    fail(node, "min 和 max 至少需要两个数")
            elif isinstance(f, ast.Name) and f.id == "print" and isinstance(parent, ast.Expr) and not keys:
                return
            elif (isinstance(f, ast.Name) and f.id == "range" and isinstance(parent, ast.For)
                  and not keys and 1 <= len(node.args) <= 3):
                return
            else:
                fail(node, "只能调用已定义函数、arm 接口和支持的内置函数")
        except TypeError as exc:
            fail(node, f"参数错误 · {exc}")

    def rows(self, read):
        runtime = Interpreter(self, read)
        return runtime.block(self.tree.body, runtime.globals)

    def preview(self, feedback, check_target):
        # 独立副本模拟到位。电流和力矩保持预览时的快照值。
        values = feedback.copy()
        rows = []
        origin = None
        for row in self.rows(lambda kind, index: values.get((kind, index))):
            p = row.get("params", {})
            kind = row["type"]
            try:
                if kind in JOINT_STEPS:
                    key = ("angle", p["joint_id"])
                    if row.get("sweep_step", 1) == 1:
                        origin = values.get(key)
                    if origin is None and kind != "joint_absolute":
                        raise ValueError("缺少起点反馈，请检查标定与连接或先设置绝对目标")
                    target = joint_command(row, origin, check_target)["target_angle"]
                    row["preview_deg"] = values[key] = target
                elif kind == "movej":
                    check_target(kind, p)
                    for joint, value in enumerate(p["target"], 1):
                        values["angle", joint] = value
            except ValueError as exc:
                raise ValueError(f"第 {row['line']} 行 · {exc}") from exc
            rows.append(row)
        return rows


class Returned(Exception):
    pass


class Interpreter:
    """每次遇到动作即让出控制。下一次读取发生在前一步已完成且执行器允许继续时。"""

    def __init__(self, script, read):
        self.script, self.read = script, read
        self.globals = {}
        self.stack = []
        self.budget = 20000
        self.remaining = MAX_ROWS
        self.logs = 0
        self.line = 1

    def tick(self, node):
        self.line = node.lineno
        self.budget -= 1
        if self.budget < 0:
            fail(node, "计算量过大，请缩短循环")

    def lookup(self, name, env):
        if name in env:
            return env[name]
        if self.stack and name not in self.script.locals[self.stack[-1]] and name in self.globals:
            return self.globals[name]
        raise ValueError(f"变量 {name} 尚未赋值")

    def block(self, statements, env):
        for stmt in statements:
            self.tick(stmt)
            try:
                if isinstance(stmt, ast.Assign):
                    env[stmt.targets[0].id] = yield from self.expr(stmt.value, env)
                elif isinstance(stmt, ast.AugAssign):
                    old = numeric(self.lookup(stmt.target.id, env))
                    rhs = yield from self.expr(stmt.value, env)
                    env[stmt.target.id] = numeric(BINARY[type(stmt.op)](old, numeric(rhs)))
                elif isinstance(stmt, ast.For):
                    args = []
                    for arg in stmt.iter.args:
                        value = yield from self.expr(arg, env)
                        if type(value) is not int:
                            fail(arg, "range 需要整数")
                        args.append(numeric(value))
                    seq = range(*args)
                    if len(seq) > MAX_ROWS:
                        fail(stmt, f"单个循环最多 {MAX_ROWS} 次")
                    for i in seq:
                        env[stmt.target.id] = i
                        yield from self.block(stmt.body, env)
                elif isinstance(stmt, ast.If):
                    condition = yield from self.expr(stmt.test, env)
                    yield from self.block(stmt.body if condition else stmt.orelse, env)
                elif isinstance(stmt, ast.Expr):
                    yield from self.expr(stmt.value, env)
                elif isinstance(stmt, ast.Return):
                    value = (yield from self.expr(stmt.value, env)) if stmt.value else None
                    raise Returned(value)
                # 顶层 def 已登记，pass 无动作。
            except (TypeError, ValueError, ArithmeticError) as exc:
                if str(exc).startswith("第 "):
                    raise
                raise ValueError(f"第 {self.line} 行 · {exc}") from exc

    def expr(self, node, env):
        self.tick(node)
        if isinstance(node, ast.Constant):
            v = node.value
            if isinstance(v, str):
                v.encode("utf-8")
            return numeric(v) if type(v) in (int, float) else v
        if isinstance(node, ast.Name):
            return self.lookup(node.id, env)
        if isinstance(node, (ast.List, ast.Tuple)):
            values = []
            for item in node.elts:
                values.append(numeric((yield from self.expr(item, env))))
            return values
        if isinstance(node, ast.UnaryOp):
            v = yield from self.expr(node.operand, env)
            if isinstance(node.op, ast.Not):
                return not v
            return -numeric(v) if isinstance(node.op, ast.USub) else numeric(v)
        if isinstance(node, ast.BinOp):
            a = yield from self.expr(node.left, env)
            b = yield from self.expr(node.right, env)
            return numeric(BINARY[type(node.op)](numeric(a), numeric(b)))
        if isinstance(node, ast.Compare):
            a = yield from self.expr(node.left, env)
            for op, right in zip(node.ops, node.comparators):
                b = yield from self.expr(right, env)
                if not COMPARE[type(op)](a, b):
                    return False
                a = b
            return True
        if isinstance(node, ast.BoolOp):
            for child in node.values:
                v = yield from self.expr(child, env)
                if bool(v) == isinstance(node.op, ast.Or):
                    break
            return v
        if not isinstance(node, ast.Call):
            fail(node, "不支持的表达式")
        args, kwargs = [], {}
        for arg in node.args:
            args.append((yield from self.expr(arg, env)))
        for kw in node.keywords:
            kwargs[kw.arg] = yield from self.expr(kw.value, env)
        self.line = node.lineno
        f = node.func
        if isinstance(f, ast.Attribute):
            if f.attr in SENSORS:
                index = args[0]
                if type(index) is not int or not 1 <= index <= 6:
                    fail(node, "关节或 CAN 编号应为 1–6")
                v = self.read(f.attr, index)
                if v is None:
                    fail(node, f"{f.attr}({index}) 缺少有效反馈")
                return numeric(v)
            action = ACTIONS[f.attr](*args, **kwargs)
            kind = action["type"]
            if kind == "joint_sweep":
                p = action["params"]
                count, cycles = p["count"], p["cycles"]
                if (type(count) is int and type(cycles) is int
                        and count * cycles * (4 if p["dwell_s"] else 2) > self.remaining):
                    fail(node, f"脚本展开后最多 {MAX_ROWS} 步")
            if kind in JOINT_STEPS:
                rows = joint_rows(kind, action, self.remaining)
            else:
                rows = [action]
        elif f.id == "print":
            text = " ".join(str(a) for a in args)
            self.logs += 1
            if self.logs > 100 or len(text) > 256:
                fail(node, "最多输出 100 条日志，每条 256 字符")
            rows = [dict(type="log", text=text)]
        elif f.id in MATH:
            return numeric(MATH[f.id](*map(numeric, args)))
        else:
            if f.id in self.stack or len(self.stack) >= 8:
                fail(node, "不支持递归，函数最多嵌套 8 层")
            fn = self.script.functions[f.id]
            self.stack.append(f.id)
            try:
                local = signature(fn).bind(*args, **kwargs).arguments
                yield from self.block(fn.body, local)
            except Returned as result:
                return result.args[0]
            finally:
                self.stack.pop()
            return None
        for row in rows:
            self.remaining -= 1
            if self.remaining < 0:
                fail(node, f"脚本展开后最多 {MAX_ROWS} 步")
            yield dict(row, line=node.lineno)
