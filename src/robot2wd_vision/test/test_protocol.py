"""Giao thức HuskyLens: các khung mẫu lấy nguyên từ 'HUSKYLENS Protocol.md' (v0.5.1) của DFRobot."""
from robot2wd_vision.huskylens_protocol import (
    ALGORITHMS, Block, FrameParser, ProtocolError, build_frame, decode_result,
    CMD_REQUEST_BLOCKS, CMD_REQUEST_KNOCK, CMD_REQUEST_ALGORITHM, CMD_RETURN_INFO, CMD_RETURN_BLOCK, CMD_RETURN_ARROW)

DOC_BLOCK = bytes([0x55, 0xAA, 0x11, 0x0A, 0x2A, 0x2C, 0x01, 0xC8, 0x00, 0x0A, 0x00, 0x14, 0x00, 0x01, 0x00, 0x58])
DOC_INFO = bytes([0x55, 0xAA, 0x11, 0x0A, 0x29, 0x01, 0x00, 0x01, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4A])
# Tài liệu ghi checksum 0x5A cho khung ARROW mẫu, nhưng khung này chỉ khác khung BLOCK (checksum 0x58) ở byte lệnh
# 0x2B = 0x2A + 1, nên checksum đúng là 0x59 (lỗi đánh máy trong tài liệu). Thư viện Arduino cũng tính tổng như vậy.
DOC_ARROW = bytes([0x55, 0xAA, 0x11, 0x0A, 0x2B, 0x2C, 0x01, 0xC8, 0x00, 0x0A, 0x00, 0x14, 0x00, 0x01, 0x00, 0x59])


def test_request_frames_match_the_document():
    assert build_frame(CMD_REQUEST_BLOCKS) == bytes([0x55, 0xAA, 0x11, 0x00, 0x21, 0x31])
    assert build_frame(CMD_REQUEST_KNOCK) == bytes([0x55, 0xAA, 0x11, 0x00, 0x2C, 0x3C])
    assert build_frame(CMD_REQUEST_ALGORITHM, bytes([0x01, 0x00])) == bytes([0x55, 0xAA, 0x11, 0x02, 0x2D, 0x01, 0x00, 0x40])


def test_algorithm_ids_match_the_document():
    assert ALGORITHMS["tag_recognition"] == 5 and ALGORITHMS["object_tracking"] == 1
    assert ALGORITHMS["face_recognition"] == 0 and ALGORITHMS["object_classification"] == 6


def test_parser_decodes_document_frames():
    frames = FrameParser().feed(DOC_INFO + DOC_BLOCK)
    assert [f.command for f in frames] == [CMD_RETURN_INFO, CMD_RETURN_BLOCK]
    result = decode_result(frames)
    assert result.count == 1 and result.learned == 1 and result.frame == 5
    assert result.blocks == [Block(x=300, y=200, w=10, h=20, id=1)]


def test_parser_handles_frames_split_across_16_byte_reads_and_leading_garbage():
    stream = bytes([0x00, 0xFF, 0x55]) + DOC_INFO + DOC_BLOCK
    p = FrameParser()
    frames = []
    for i in range(0, len(stream), 16):
        frames += p.feed(stream[i:i + 16])
    assert [f.command for f in frames] == [CMD_RETURN_INFO, CMD_RETURN_BLOCK]


def test_parser_drops_frames_with_bad_checksum():
    bad = bytearray(DOC_BLOCK)
    bad[-1] ^= 0xFF
    assert FrameParser().feed(bytes(bad) + DOC_INFO)[0].command == CMD_RETURN_INFO


def test_arrows_are_separated_from_blocks():
    info = bytearray(DOC_INFO)
    info[5] = 2  # 2 đối tượng
    info[-1] = (sum(info[:-1])) & 0xFF
    result = decode_result(FrameParser().feed(bytes(info) + DOC_BLOCK + DOC_ARROW))
    assert len(result.blocks) == 1 and len(result.arrows) == 1


def test_decode_requires_info_first_and_enough_objects():
    import pytest
    with pytest.raises(ProtocolError):
        decode_result(FrameParser().feed(DOC_BLOCK))
    info = bytearray(DOC_INFO)
    info[5] = 3
    info[-1] = (sum(info[:-1])) & 0xFF
    with pytest.raises(ProtocolError):
        decode_result(FrameParser().feed(bytes(info) + DOC_BLOCK))
