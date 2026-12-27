"""Adaptive pure pursuit on the near-to-far OpenCV lane midpoint path."""
from math import atan, hypot, sqrt


def ground_path(path, width, height):
    # Approximate flat-floor projection in lane widths. On the 640x360
    # straight, the lane spans ~350 px at row 360 and ~135 at row 270.
    points = []
    for x, y in path:
        depth = 360*y/height - 213
        if depth > 15:
            scale = 2.4*depth
            points.append(((640*x/width-320)/scale, .35+330/scale))
    return points


def pursuit_target(points):
    """Shorten the radius on turns and intersect the path with the circle."""
    x0, y0 = points[0]
    bend = max(abs(x-x0)/max(y-y0, .25) for x,y in points[1:])
    radius = 1.95 - .55*min(1., bend/.65)
    if hypot(x0,y0) >= radius:
        return points[0]
    for x,y in points[1:]:
        if hypot(x,y) >= radius:
            dx,dy = x-x0,y-y0
            a = dx*dx+dy*dy
            b = x0*dx+y0*dy
            c = x0*x0+y0*y0-radius*radius
            t = (-b+sqrt(b*b-a*c))/a
            return x0+t*dx, y0+t*dy
        x0,y0 = x,y
    return points[-1]


def pursuit_steering(path, width, height):
    points = ground_path(path, width, height)
    if len(points) < 2:
        return None
    x, y = pursuit_target(points)
    curvature = 2*x/(x*x+y*y)
    # Effective wheelbase (lane widths) and full-lock angle (radians)
    # are estimates for this RC car. Retain its existing left trim.
    turn = atan(.48*curvature)/.18 - .15
    return 50 + 50*max(-1., min(1., turn))
