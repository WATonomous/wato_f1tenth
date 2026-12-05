# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Image messages -> numpy arrays for cuVSLAM (8-bit mono only: the infrared pair).

The "zstd" image_transport plugin (image_transport_plugins, zstd_image_transport) despite its
name compresses with zlib (gzip header). Its CompressedImage.data is:
height u32 | width u32 | is_bigendian u8 | step u32 | len(encoding) u32 | encoding | gzip(pixels),
little endian (zstd_publisher.cpp).
"""

import struct
import zlib

import numpy as np

MONO_ENCODINGS = ("mono8", "8UC1")


def _mono_view(buf, height, width, step, encoding):
    if encoding not in MONO_ENCODINGS:
        raise ValueError(f"expected an 8-bit mono image, got encoding {encoding!r}")
    arr = np.frombuffer(buf, dtype=np.uint8)
    if arr.size < height * step:
        raise ValueError(f"image data {arr.size} B < height*step {height * step} B")
    return arr[: height * step].reshape(height, step)[:, :width]


def decode_zstd_transport(data):
    """CompressedImage.data from the zstd plugin -> (height, width) uint8 array."""
    data = bytes(data)
    if len(data) < 17:
        raise ValueError("zstd image payload shorter than its 17-byte header")
    height, width = struct.unpack_from("<II", data, 0)
    step, enc_len = struct.unpack_from("<II", data, 9)
    encoding = data[17 : 17 + enc_len].decode("ascii")
    pixels = zlib.decompress(data[17 + enc_len :], wbits=47)  # 47: zlib or gzip header
    return np.ascontiguousarray(_mono_view(pixels, height, width, step, encoding))


def image_to_array(msg):
    """sensor_msgs/Image (mono8) -> (height, width) uint8 array."""
    return np.ascontiguousarray(
        _mono_view(bytes(msg.data), msg.height, msg.width, msg.step, msg.encoding)
    )


def to_array(msg):
    """Image or zstd CompressedImage -> array."""
    if hasattr(msg, "format"):  # CompressedImage
        if msg.format != "zstd":
            raise ValueError(
                f"unsupported CompressedImage format {msg.format!r} (only zstd)"
            )
        return decode_zstd_transport(msg.data)
    return image_to_array(msg)
