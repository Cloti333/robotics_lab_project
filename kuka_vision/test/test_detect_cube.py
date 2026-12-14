from kuka_vision.detect_cube import face_error


def test_cube_beats_a_piece_of_drone_arm():
    cube = face_error([0.035, 0.038], 0.04)  # measured on the tray
    assert cube < 0.003
    for arm in ([0.075, 0.06], [0.06, 0.02], [0.02, 0.018]):
        assert face_error(arm, 0.04) > 3 * cube
