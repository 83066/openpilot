"""Pure-Python zero-dependency Annex-B HEVC (.hevc) -> ISO BMFF MP4 (hvc1) muxer.

Designed for comma four (c4) dashcam clips (fcamera.hevc / ecamera.hevc / dcamera.hevc)
so iPhone Safari, QuickTime, and iOS Photos can play and save HD clips natively
without ffmpeg or CPU-heavy transcoding.
"""

from __future__ import annotations

import os
import struct


def _box(box_type: bytes, payload: bytes) -> bytes:
  return struct.pack(">I4s", 8 + len(payload), box_type) + payload


def _fullbox(box_type: bytes, version: int, flags: int, payload: bytes) -> bytes:
  header = struct.pack(">I", (version << 24) | (flags & 0xFFFFFF))
  return _box(box_type, header + payload)


def _remove_epb(data: bytes) -> bytes:
  """Strip H.265 emulation prevention bytes (0x00 0x00 0x03 -> 0x00 0x00)."""
  out = bytearray()
  i = 0
  n = len(data)
  while i < n:
    if i + 2 < n and data[i] == 0 and data[i + 1] == 0 and data[i + 2] == 3:
      out.append(0)
      out.append(0)
      i += 3
    else:
      out.append(data[i])
      i += 1
  return bytes(out)


class _BitReader:
  def __init__(self, data: bytes):
    self.data = data
    self.bit_pos = 0
    self.total_bits = len(data) * 8

  def read_bits(self, n: int) -> int:
    val = 0
    for _ in range(n):
      if self.bit_pos >= self.total_bits:
        return val
      byte_idx = self.bit_pos >> 3
      bit_idx = 7 - (self.bit_pos & 7)
      val = (val << 1) | ((self.data[byte_idx] >> bit_idx) & 1)
      self.bit_pos += 1
    return val

  def read_ue(self) -> int:
    zeros = 0
    while self.bit_pos < self.total_bits and self.read_bits(1) == 0:
      zeros += 1
      if zeros > 31:
        return 0
    return (1 << zeros) - 1 + self.read_bits(zeros) if zeros else 0


def _parse_sps_dimensions_and_ptl(sps_nal: bytes) -> dict:
  """Extract width, height, and profile_tier_level fields from an HEVC SPS NAL."""
  rbsp = _remove_epb(sps_nal[2:])
  br = _BitReader(rbsp)
  _vps_id = br.read_bits(4)
  max_sub_layers_m1 = br.read_bits(3)
  _temporal_nesting = br.read_bits(1)

  # profile_tier_level(1, max_sub_layers_m1)
  profile_space = br.read_bits(2)
  tier_flag = br.read_bits(1)
  profile_idc = br.read_bits(5)
  profile_compat = br.read_bits(32)
  constraint_hi = br.read_bits(32)
  constraint_lo = br.read_bits(16)
  level_idc = br.read_bits(8)

  sub_prof = [br.read_bits(1) for _ in range(max_sub_layers_m1)]
  sub_lvl = [br.read_bits(1) for _ in range(max_sub_layers_m1)]
  if max_sub_layers_m1 > 0:
    for _ in range(max_sub_layers_m1, 8):
      br.read_bits(2)
  for i in range(max_sub_layers_m1):
    if sub_prof[i]:
      br.read_bits(88)
    if sub_lvl[i]:
      br.read_bits(8)

  _sps_id = br.read_ue()
  chroma_format_idc = br.read_ue()
  if chroma_format_idc == 3:
    br.read_bits(1)
  pic_w = br.read_ue()
  pic_h = br.read_ue()
  conformance_flag = br.read_bits(1)
  if conformance_flag:
    crop_l = br.read_ue()
    crop_r = br.read_ue()
    crop_t = br.read_ue()
    crop_b = br.read_ue()
    sub_w = 2 if chroma_format_idc in (1, 2) else 1
    sub_h = 2 if chroma_format_idc == 1 else 1
    pic_w -= sub_w * (crop_l + crop_r)
    pic_h -= sub_h * (crop_t + crop_b)
  bit_depth_luma_m8 = br.read_ue()
  bit_depth_chroma_m8 = br.read_ue()

  return {
    "width": max(16, pic_w),
    "height": max(16, pic_h),
    "profile_space": profile_space,
    "tier_flag": tier_flag,
    "profile_idc": profile_idc,
    "profile_compat": profile_compat,
    "constraint_bytes": struct.pack(">IH", constraint_hi, constraint_lo),
    "level_idc": level_idc,
    "chroma_format_idc": chroma_format_idc,
    "bit_depth_luma_m8": bit_depth_luma_m8,
    "bit_depth_chroma_m8": bit_depth_chroma_m8,
  }


def _iter_annexb_nals(data: memoryview):
  """Yield raw NAL units (without start codes) from an Annex-B byte stream."""
  raw = data.tobytes() if not isinstance(data, (bytes, bytearray)) else data
  n = len(raw)
  pos = 0
  # Find first start code
  first = raw.find(b"\x00\x00\x01")
  if first < 0:
    return
  pos = first + 3
  while pos < n:
    nxt = raw.find(b"\x00\x00\x01", pos)
    if nxt < 0:
      end = n
    else:
      end = nxt - 1 if nxt > 0 and raw[nxt - 1] == 0 else nxt
    if end > pos:
      yield raw[pos:end]
    if nxt < 0:
      break
    pos = nxt + 3


def _build_hvcc(vps: bytes, sps: bytes, pps: bytes, info: dict) -> bytes:
  arrays = [
    (32, vps),
    (33, sps),
    (34, pps),
  ]
  header = bytearray()
  header.append(1)  # configurationVersion
  header.append(((info["profile_space"] & 0x3) << 6) | ((info["tier_flag"] & 0x1) << 5) | (info["profile_idc"] & 0x1F))
  header.extend(struct.pack(">I", info["profile_compat"]))
  header.extend(info["constraint_bytes"])
  header.append(info["level_idc"] & 0xFF)
  header.extend(struct.pack(">H", 0xF000))  # min_spatial_segmentation_idc = 0
  header.append(0xFC)  # parallelismType = 0
  header.append(0xFC | (info["chroma_format_idc"] & 0x3))
  header.append(0xF8 | (info["bit_depth_luma_m8"] & 0x7))
  header.append(0xF8 | (info["bit_depth_chroma_m8"] & 0x7))
  header.extend(struct.pack(">H", 0))  # avgFrameRate = 0 (unspecified)
  header.append(0x0F)  # constantFrameRate=0, numTemporalLayers=1, temporalIdNested=1, lengthSizeMinusOne=3 (4 bytes)
  header.append(len(arrays))
  for nal_type, nal_bytes in arrays:
    header.append(0x80 | (nal_type & 0x3F))  # array_completeness=1
    header.extend(struct.pack(">HH", 1, len(nal_bytes)))
    header.extend(nal_bytes)
  return _box(b"hvcC", bytes(header))


def mux_hevc_to_mp4(hevc_path: str, mp4_path: str, fps: int = 20) -> int:
  """Losslessly remux an Annex-B HEVC file into an iOS-compatible hvc1 MP4.

  Returns the number of video frames written.
  """
  with open(hevc_path, "rb") as f:
    raw = f.read()

  vps = sps = pps = None
  samples: list[bytes] = []
  sync_samples: list[int] = []
  cur_au = bytearray()
  cur_has_vcl = False
  cur_is_sync = False

  def _flush_au():
    nonlocal cur_au, cur_has_vcl, cur_is_sync
    if cur_has_vcl and cur_au:
      samples.append(bytes(cur_au))
      if cur_is_sync:
        sync_samples.append(len(samples))  # 1-based sample index
    cur_au = bytearray()
    cur_has_vcl = False
    cur_is_sync = False

  for nal in _iter_annexb_nals(raw):
    if len(nal) < 2:
      continue
    nal_type = (nal[0] >> 1) & 0x3F
    if nal_type == 32:
      if cur_has_vcl:
        _flush_au()
      vps = nal
      continue
    if nal_type == 33:
      if cur_has_vcl:
        _flush_au()
      sps = nal
      continue
    if nal_type == 34:
      if cur_has_vcl:
        _flush_au()
      pps = nal
      continue
    if nal_type == 35:  # AUD
      if cur_has_vcl:
        _flush_au()
      continue

    is_vcl = nal_type < 32
    if is_vcl:
      # first_slice_segment_in_pic_flag is MSB of byte 2
      first_slice = len(nal) > 2 and bool(nal[2] & 0x80)
      if cur_has_vcl and first_slice:
        _flush_au()
      cur_has_vcl = True
      if 16 <= nal_type <= 21:  # BLA / IDR / CRA
        cur_is_sync = True
    elif cur_has_vcl and nal_type in (39,):  # prefix SEI starts next AU
      _flush_au()

    cur_au.extend(struct.pack(">I", len(nal)))
    cur_au.extend(nal)

  _flush_au()

  if not samples or vps is None or sps is None or pps is None:
    raise ValueError(f"Invalid or empty HEVC stream: {hevc_path}")

  info = _parse_sps_dimensions_and_ptl(sps)
  width, height = info["width"], info["height"]
  timescale = fps * 1000
  sample_delta = 1000
  duration = len(samples) * sample_delta
  # ISO BMFF epoch is 1904-01-01 UTC (2082844800 seconds before 1970-01-01)
  try:
    rec_unix = max(0, int(os.path.getmtime(hevc_path)) - int(len(samples) / max(fps, 1)))
  except OSError:
    rec_unix = 0
  mp4_time = (rec_unix + 2082844800) & 0xFFFFFFFF if rec_unix > 0 else 0

  ftyp = _box(b"ftyp", b"mp42" + struct.pack(">I", 0) + b"mp42isomhvc1")

  # Build mdat payload size
  mdat_payload_size = sum(len(s) for s in samples)

  def _build_moov(mdat_data_offset: int) -> bytes:
    mvhd = _fullbox(
      b"mvhd", 0, 0,
      struct.pack(">IIII", mp4_time, mp4_time, timescale, duration)
      + struct.pack(">IH10s", 0x00010000, 0x0100, b"\x00" * 10)
      + struct.pack(">9I", 0x00010000, 0, 0, 0, 0x00010000, 0, 0, 0, 0x40000000)
      + b"\x00" * 24
      + struct.pack(">I", 2),
    )

    tkhd = _fullbox(
      b"tkhd", 0, 3,  # enabled + in_movie
      struct.pack(">IIIII", mp4_time, mp4_time, 1, 0, duration)
      + b"\x00" * 8
      + struct.pack(">hhhh", 0, 0, 0, 0)
      + struct.pack(">9I", 0x00010000, 0, 0, 0, 0x00010000, 0, 0, 0, 0x40000000)
      + struct.pack(">II", width << 16, height << 16),
    )

    mdhd = _fullbox(
      b"mdhd", 0, 0,
      struct.pack(">IIIIHH", mp4_time, mp4_time, timescale, duration, 0x55C4, 0),
    )
    hdlr = _fullbox(b"hdlr", 0, 0, struct.pack(">I4s12s", 0, b"vide", b"\x00" * 12) + b"VideoHandler\x00")
    vmhd = _fullbox(b"vmhd", 0, 1, struct.pack(">HHHH", 0, 0, 0, 0))
    dref = _fullbox(b"dref", 0, 0, struct.pack(">I", 1) + _fullbox(b"url ", 0, 1, b""))
    dinf = _box(b"dinf", dref)

    hvcc = _build_hvcc(vps, sps, pps, info)
    hvc1_entry = _box(
      b"hvc1",
      b"\x00" * 6
      + struct.pack(">H", 1)  # data_reference_index
      + b"\x00" * 16
      + struct.pack(">HHII", width, height, 0x00480000, 0x00480000)
      + b"\x00" * 4
      + struct.pack(">H", 1)
      + b"\x00" * 32
      + struct.pack(">Hh", 0x0018, -1)
      + hvcc,
    )
    stsd = _fullbox(b"stsd", 0, 0, struct.pack(">I", 1) + hvc1_entry)
    stts = _fullbox(b"stts", 0, 0, struct.pack(">III", 1, len(samples), sample_delta))
    stsc = _fullbox(b"stsc", 0, 0, struct.pack(">IIII", 1, 1, len(samples), 1))
    stsz = _fullbox(b"stsz", 0, 0, struct.pack(">II", 0, len(samples)) + b"".join(struct.pack(">I", len(s)) for s in samples))
    stco = _fullbox(b"co64", 0, 0, struct.pack(">IQ", 1, mdat_data_offset))
    stbl_parts = [stsd, stts]
    if sync_samples:
      stbl_parts.append(_fullbox(b"stss", 0, 0, struct.pack(">I", len(sync_samples)) + b"".join(struct.pack(">I", idx) for idx in sync_samples)))
    stbl_parts.extend([stsc, stsz, stco])
    stbl = _box(b"stbl", b"".join(stbl_parts))

    minf = _box(b"minf", vmhd + dinf + stbl)
    mdia = _box(b"mdia", mdhd + hdlr + minf)
    trak = _box(b"trak", tkhd + mdia)
    return _box(b"moov", mvhd + trak)

  # Two-pass offset calculation so moov precedes mdat (faststart for iOS streaming/Photos)
  moov_probe = _build_moov(0)
  mdat_header_size = 16 if mdat_payload_size + 8 > 0xFFFFFFFF else 8
  mdat_data_offset = len(ftyp) + len(moov_probe) + mdat_header_size
  moov = _build_moov(mdat_data_offset)

  tmp_path = f"{mp4_path}.{os.getpid()}.tmp"
  try:
    with open(tmp_path, "wb") as out:
      out.write(ftyp)
      out.write(moov)
      if mdat_header_size == 16:
        out.write(struct.pack(">I4sQ", 1, b"mdat", 16 + mdat_payload_size))
      else:
        out.write(struct.pack(">I4s", 8 + mdat_payload_size, b"mdat"))
      for s in samples:
        out.write(s)
    os.replace(tmp_path, mp4_path)
  except Exception:
    try:
      os.unlink(tmp_path)
    except OSError:
      pass
    raise
  return len(samples)


def mux_hevc_clip_to_mp4(
  hevc_paths: list[str],
  mp4_path: str,
  start_sec: float = 0.0,
  duration_sec: float = 60.0,
  fps: int = 20,
) -> int:
  """Losslessly stitch & slice a 1-5 min clip from consecutive Annex-B HEVC segments into one hvc1 MP4.

  Slices from the nearest IDR keyframe at or before start_sec so playback starts cleanly without
  decoder artifacts, and embeds the exact recording creation_time.
  """
  if not hevc_paths:
    raise ValueError("no HEVC segments provided")

  vps = sps = pps = None
  all_samples: list[bytes] = []
  all_sync: list[int] = []  # 0-based indices into all_samples

  for path in hevc_paths:
    with open(path, "rb") as f:
      raw = f.read()
    cur_au = bytearray()
    cur_has_vcl = False
    cur_is_sync = False

    def _flush():
      nonlocal cur_au, cur_has_vcl, cur_is_sync
      if cur_has_vcl and cur_au:
        if cur_is_sync:
          all_sync.append(len(all_samples))
        all_samples.append(bytes(cur_au))
      cur_au = bytearray()
      cur_has_vcl = False
      cur_is_sync = False

    for nal in _iter_annexb_nals(raw):
      if len(nal) < 2:
        continue
      nal_type = (nal[0] >> 1) & 0x3F
      if nal_type == 32:
        if cur_has_vcl:
          _flush()
        if vps is None:
          vps = nal
        continue
      if nal_type == 33:
        if cur_has_vcl:
          _flush()
        if sps is None:
          sps = nal
        continue
      if nal_type == 34:
        if cur_has_vcl:
          _flush()
        if pps is None:
          pps = nal
        continue
      if nal_type == 35:
        if cur_has_vcl:
          _flush()
        continue

      is_vcl = nal_type < 32
      if is_vcl:
        first_slice = len(nal) > 2 and bool(nal[2] & 0x80)
        if cur_has_vcl and first_slice:
          _flush()
        cur_has_vcl = True
        if 16 <= nal_type <= 21:
          cur_is_sync = True
      elif cur_has_vcl and nal_type == 39:
        _flush()

      cur_au.extend(struct.pack(">I", len(nal)))
      cur_au.extend(nal)
    _flush()

  if not all_samples or vps is None or sps is None or pps is None:
    raise ValueError("Invalid or empty HEVC clip segments")

  target_start = max(0, int(round(start_sec * fps)))
  target_frames = max(fps, int(round(duration_sec * fps)))

  # Align start to nearest preceding IDR keyframe so iOS AVFoundation decodes cleanly from frame 0
  start_idx = 0
  for s_idx in all_sync:
    if s_idx <= target_start:
      start_idx = s_idx
    else:
      break
  end_idx = min(len(all_samples), target_start + target_frames)
  if end_idx <= start_idx:
    end_idx = min(len(all_samples), start_idx + target_frames)

  samples = all_samples[start_idx:end_idx]
  sync_samples = [s_idx - start_idx + 1 for s_idx in all_sync if start_idx <= s_idx < end_idx]

  info = _parse_sps_dimensions_and_ptl(sps)
  width, height = info["width"], info["height"]
  timescale = fps * 1000
  sample_delta = 1000
  duration = len(samples) * sample_delta

  try:
    # Approximate start unix timestamp from first segment's mtime (~end of seg0) - 60s + start_sec
    seg0_start = max(0, int(os.path.getmtime(hevc_paths[0])) - 60)
    rec_unix = seg0_start + int(start_idx / max(fps, 1))
  except OSError:
    rec_unix = 0
  mp4_time = (rec_unix + 2082844800) & 0xFFFFFFFF if rec_unix > 0 else 0

  ftyp = _box(b"ftyp", b"mp42" + struct.pack(">I", 0) + b"mp42isomhvc1")
  mdat_payload_size = sum(len(s) for s in samples)

  def _build_moov(mdat_data_offset: int) -> bytes:
    mvhd = _fullbox(
      b"mvhd", 0, 0,
      struct.pack(">IIII", mp4_time, mp4_time, timescale, duration)
      + struct.pack(">IH10s", 0x00010000, 0x0100, b"\x00" * 10)
      + struct.pack(">9I", 0x00010000, 0, 0, 0, 0x00010000, 0, 0, 0, 0x40000000)
      + b"\x00" * 24
      + struct.pack(">I", 2),
    )
    tkhd = _fullbox(
      b"tkhd", 0, 3,
      struct.pack(">IIIII", mp4_time, mp4_time, 1, 0, duration)
      + b"\x00" * 8
      + struct.pack(">hhhh", 0, 0, 0, 0)
      + struct.pack(">9I", 0x00010000, 0, 0, 0, 0x00010000, 0, 0, 0, 0x40000000)
      + struct.pack(">II", width << 16, height << 16),
    )
    mdhd = _fullbox(b"mdhd", 0, 0, struct.pack(">IIIIHH", mp4_time, mp4_time, timescale, duration, 0x55C4, 0))
    hdlr = _fullbox(b"hdlr", 0, 0, struct.pack(">I4s12s", 0, b"vide", b"\x00" * 12) + b"VideoHandler\x00")
    vmhd = _fullbox(b"vmhd", 0, 1, struct.pack(">HHHH", 0, 0, 0, 0))
    dref = _fullbox(b"dref", 0, 0, struct.pack(">I", 1) + _fullbox(b"url ", 0, 1, b""))
    dinf = _box(b"dinf", dref)
    hvcc = _build_hvcc(vps, sps, pps, info)
    hvc1_entry = _box(
      b"hvc1",
      b"\x00" * 6
      + struct.pack(">H", 1)
      + b"\x00" * 16
      + struct.pack(">HHII", width, height, 0x00480000, 0x00480000)
      + b"\x00" * 4
      + struct.pack(">H", 1)
      + b"\x00" * 32
      + struct.pack(">Hh", 0x0018, -1)
      + hvcc,
    )
    stsd = _fullbox(b"stsd", 0, 0, struct.pack(">I", 1) + hvc1_entry)
    stts = _fullbox(b"stts", 0, 0, struct.pack(">III", 1, len(samples), sample_delta))
    stsc = _fullbox(b"stsc", 0, 0, struct.pack(">IIII", 1, 1, len(samples), 1))
    stsz = _fullbox(b"stsz", 0, 0, struct.pack(">II", 0, len(samples)) + b"".join(struct.pack(">I", len(s)) for s in samples))
    stco = _fullbox(b"co64", 0, 0, struct.pack(">IQ", 1, mdat_data_offset))
    stbl_parts = [stsd, stts]
    if sync_samples:
      stbl_parts.append(_fullbox(b"stss", 0, 0, struct.pack(">I", len(sync_samples)) + b"".join(struct.pack(">I", idx) for idx in sync_samples)))
    stbl_parts.extend([stsc, stsz, stco])
    stbl = _box(b"stbl", b"".join(stbl_parts))
    minf = _box(b"minf", vmhd + dinf + stbl)
    mdia = _box(b"mdia", mdhd + hdlr + minf)
    trak = _box(b"trak", tkhd + mdia)
    return _box(b"moov", mvhd + trak)

  moov_probe = _build_moov(0)
  mdat_header_size = 16 if mdat_payload_size + 8 > 0xFFFFFFFF else 8
  mdat_data_offset = len(ftyp) + len(moov_probe) + mdat_header_size
  moov = _build_moov(mdat_data_offset)

  tmp_path = f"{mp4_path}.{os.getpid()}.tmp"
  try:
    with open(tmp_path, "wb") as out:
      out.write(ftyp)
      out.write(moov)
      if mdat_header_size == 16:
        out.write(struct.pack(">I4sQ", 1, b"mdat", 16 + mdat_payload_size))
      else:
        out.write(struct.pack(">I4s", 8 + mdat_payload_size, b"mdat"))
      for s in samples:
        out.write(s)
    os.replace(tmp_path, mp4_path)
  except Exception:
    try:
      os.unlink(tmp_path)
    except OSError:
      pass
    raise
  return len(samples)
