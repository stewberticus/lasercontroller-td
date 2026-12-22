"""Portable validation records. Primitive and local vertex indices are zero-based."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Issue:
    severity: str
    code: str
    message: str
    action: str
    primitive: int | None = None
    vertex: int | None = None

    @property
    def location(self):
        if self.primitive is None:
            return ''
        where = f'Primitive {self.primitive}'
        return where if self.vertex is None else f'{where}, vertex {self.vertex}'


class Invalid(ValueError):
    def __init__(self, code, message, action, primitive=None, vertex=None):
        self.issue = Issue('error', code, message, action, primitive, vertex)
        super().__init__(' / '.join(filter(None, (self.issue.location, message, action))))


WAITING = Issue('info', 'no_input', 'No geometry', 'Connect a polygon SOP and play the timeline.')
OK = Issue('ok', 'ready', 'Geometry accepted', '')
DARK = Issue('info', 'no_lit_path', 'No lit path', 'Check Intensity and the input point Cd values.')
HEADER = ('severity', 'code', 'primitive', 'vertex', 'message', 'action',
          'primitives', 'vertices', 'removed_edges', 'spacing_load_pct')


def report(problem, cycle, removed):
    """Keep the first blocking problem or all relevant warnings for the live input."""
    if problem:
        return (problem,)
    if cycle is None:
        return (WAITING,)
    issues = []
    if cycle.quality is not None and cycle.load >= 100:
        issues.append(Issue('warning', 'spacing_limit', 'Adaptive spacing reached its limit',
                            'Check refresh and simplify dense contours or shorten blank travel.'))
    if removed:
        issues.append(Issue('warning', 'duplicate_edges',
                            f'Removed {removed} duplicate edge' + ('s' if removed != 1 else ''),
                            'Check overlapping edges upstream or turn off Remove Duplicate Edges.'))
    return tuple(issues) or (OK,)


def rows(issues, primitives, vertices, removed, load):
    def index(value):
        return '' if value is None else value

    return (HEADER, *((i.severity, i.code, index(i.primitive), index(i.vertex),
                       i.message, i.action, primitives, vertices, removed, load) for i in issues))
