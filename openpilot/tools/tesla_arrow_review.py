"""Offline shape check for one tightly cropped illuminated arrow. Compare with CAN only for annotated lanes and aligned timestamps (seconds)."""


def direction(rgb):
  """RGB rows (8 bit). Reject uncertain or multi-component crops."""
  h = len(rgb)
  w = len(rgb[0]) if h else 0
  if min(w, h) < 12 or any(len(row) != w for row in rgb):
    return "unknown"
  points = {(x, y) for y, row in enumerate(rgb) for x, (r, g, b) in enumerate(row)
            if max(r, g) >= 100 and max(r, g) > b+50}
  if not points:
    return "unknown"
  todo = [next(iter(points))]
  component = set(todo)
  while todo:
    x, y = todo.pop()
    for pt in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
      if pt in points and pt not in component:
        component.add(pt)
        todo.append(pt)
  if len(component) < .95*len(points):
    return "unknown"
  xs, ys = zip(*component)
  left, top = min(xs), min(ys)
  width, height = max(xs)-left+1, max(ys)-top+1
  if min(width, height) < 10 or not .6 <= width/height <= 1.7:
    return "unknown"
  scores = {}
  for name in ("left", "right", "straight", "down"):
    hit = union = 0
    for i in range(width):
      for j in range(height):
        x, y = (i+.5)/width, (j+.5)/height
        u, v = {"left": (x,y), "right": (1-x,y), "straight": (y,x), "down": (1-y,x)}[name]
        shape = (u <= .55 and abs(v-.5) <= u) or (u >= .4 and abs(v-.5) < .14)
        lit = (left+i, top+j) in component
        hit += shape and lit
        union += shape or lit
    scores[name] = hit/union
  best, second = sorted(scores, key=scores.get, reverse=True)[:2]
  return best if best != "down" and scores[best] >= .72 and scores[best]-scores[second] >= .15 else "unknown"


def review_head(rgb, *, can_color, can_ts, image_ts, lane=None, ego_lane=None, movement=None):
  """Offline only. Lane IDs must come from a verified annotation, never from lamp position."""
  import math
  arrow = direction(rgb)
  pixels = [(r, g) for row in rgb for r, g, b in row if max(r, g) >= 100 and max(r, g) > b + 50]
  color = "unknown"
  if len(pixels) >= 30:
    votes = {"red": sum(r > 2*g for r, g in pixels), "green": sum(g > 2*r for r, g in pixels),
             "yellow": sum(.7*r <= g <= 1.2*r for r, g in pixels)}
    best = max(votes, key=votes.get)
    if votes[best] >= .9 * len(pixels):
      color = best
  result = dict(arrow=arrow, color=color, association="unknown", comparison="unknown")
  if not all(math.isfinite(t) and t > 0 for t in (can_ts, image_ts)) or abs(can_ts-image_ts) > .15:
    result["comparison"] = "unaligned"
    return result
  if lane in (None, "", "unknown") or ego_lane in (None, "", "unknown"):
    return result
  if lane != ego_lane:
    result["association"] = "other_lane"
    return result
  if movement not in ("straight", "left", "right") or arrow == "unknown":
    return result
  if arrow != movement:
    result["association"] = "other_direction"
    return result
  result["association"] = "ego"
  if color != "unknown" and can_color in ("red", "green", "yellow"):
    result["comparison"] = "match" if color == can_color else "conflict"
  return result


if __name__ == "__main__":
  import argparse
  import json
  from PIL import Image

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("files", nargs="+")
  parser.add_argument("--lane")
  parser.add_argument("--ego-lane")
  parser.add_argument("--movement", choices=["left", "right", "straight"])
  parser.add_argument("--can-color", default="unknown")
  parser.add_argument("--can-ts", type=float, default=0.)
  parser.add_argument("--image-ts", type=float, default=0.)
  args = parser.parse_args()
  for filename in args.files:
    with Image.open(filename) as image:
      image = image.convert("RGB")
      image.thumbnail((128, 128))
      rgb = [[image.getpixel((x, y)) for x in range(image.width)] for y in range(image.height)]
      if not (args.can_ts or args.image_ts):
        print(filename, direction(rgb))
      else:
        print(json.dumps(dict(file=filename, **review_head(rgb, can_color=args.can_color, can_ts=args.can_ts,
                         image_ts=args.image_ts, lane=args.lane, ego_lane=args.ego_lane, movement=args.movement))))
