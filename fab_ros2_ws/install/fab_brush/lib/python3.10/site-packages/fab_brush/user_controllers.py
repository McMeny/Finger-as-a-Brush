"""
Load YOUR controller classes (pure_pursuit, PID) from fab_sim/bicycle_model.py.

bicycle_model.py runs its whole simulation at the top level, so a normal
`import` would start that sim. Instead this reads the file and runs only its
`import numpy/math` lines and its class/function definitions. Your file is
not modified, and edits to it apply on the next run (no colcon build needed,
because the source file in src/ is used when it can be found).
"""

import ast
import importlib.util
import math
import os

import numpy as np

_KEEP_IMPORTS = {'numpy', 'math'}


def find_bicycle_model():
    """Path of bicycle_model.py: the source file in src/ if found, else the installed copy."""
    env = os.environ.get('FAB_SIM_BICYCLE_MODEL')
    if env and os.path.isfile(env):
        return env
    # walk up from this file (src/fab_brush/... or install/fab_brush/...) to the workspace
    d = os.path.dirname(os.path.abspath(__file__))
    for _ in range(8):
        cand = os.path.join(d, 'src', 'fab_sim', 'fab_sim', 'bicycle_model.py')
        if os.path.isfile(cand):
            return cand
        cand = os.path.join(d, 'fab_sim', 'fab_sim', 'bicycle_model.py')
        if os.path.isfile(cand):
            return cand
        d = os.path.dirname(d)
    spec = importlib.util.find_spec('fab_sim')
    if spec and spec.submodule_search_locations:
        cand = os.path.join(list(spec.submodule_search_locations)[0], 'bicycle_model.py')
        if os.path.isfile(cand):
            return cand
    raise FileNotFoundError('Could not find fab_sim/bicycle_model.py '
                            '(set FAB_SIM_BICYCLE_MODEL to its path).')


def load_user_classes(path=None):
    """Returns a dict of the classes/functions defined in bicycle_model.py, plus 'file'."""
    path = path or find_bicycle_model()
    with open(path) as f:
        tree = ast.parse(f.read(), filename=path)

    keep = []
    for node in tree.body:
        if isinstance(node, (ast.ClassDef, ast.FunctionDef)):
            keep.append(node)
        elif isinstance(node, ast.Import) and all(a.name in _KEEP_IMPORTS for a in node.names):
            keep.append(node)
    module = ast.Module(body=keep, type_ignores=[])
    ns = {'np': np, 'math': math, '__name__': 'bicycle_model_classes'}
    exec(compile(module, path, 'exec'), ns)

    for name in ('pure_pursuit', 'PID'):
        if name not in ns:
            raise ImportError(f'{path} has no class "{name}" any more.')
    ns['file'] = path
    return ns
