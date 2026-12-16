"""Offline shape check for one tightly cropped illuminated arrow. No lane association."""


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


if __name__ == "__main__":
  import sys
  from PIL import Image
  for filename in sys.argv[1:]:
    with Image.open(filename) as image:
      image = image.convert("RGB")
      image.thumbnail((128, 128))
      print(filename, direction([[image.getpixel((x, y)) for x in range(image.width)] for y in range(image.height)]))
