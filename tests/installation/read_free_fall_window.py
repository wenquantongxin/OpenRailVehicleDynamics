"""Read height samples and a playback pose from a relocated free-fall run."""
import json
import subprocess
import sys


def check_window(executable, directory):
    with subprocess.Popen([executable], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, encoding="utf-8") as reader:
        def request(identifier, command, **arguments):
            message = dict(id=identifier, command=command, result_directory=directory, **arguments)
            reader.stdin.write(json.dumps(message) + "\n")
            reader.stdin.flush()
            answer = json.loads(reader.stdout.readline())
            assert answer["id"] == identifier and answer["ok"], answer
            return answer["result"]

        table = "observations.tsv"
        opened = request(1, "open_result")
        assert opened["has_scene"] and table in opened["tables"]
        channels = request(2, "list_channels", table=table)["channels"]
        height = next(index for index, channel in enumerate(channels)
                      if channel["column_name"] == "body.position_z_meters")
        assert channels[height]["reference_frame"] == "world" and channels[height]["unit"] == "m"
        first, last = 500_000_000, 501_000_000
        curves = request(3, "read_curves", table=table, channel_indices=[height],
                         start_nanoseconds=first, end_nanoseconds=last, pixel_width=100)["curves"]
        (curve,) = curves
        (segment,) = curve["segments"]
        for (time, position), expected in zip(segment, range(first, last + 1, 500_000), strict=True):
            assert time == expected and abs(position - (-0.5 + 0.5 * 9.81 * (time * 1e-9)**2)) < 2e-6
        scene = request(4, "read_scene")
        assert [body["name"] for body in scene["description"]["bodies"]] == ["body"]
        (frame,) = request(5, "read_scene_frames", start_nanoseconds=first + 1,
                           end_nanoseconds=last)["frames"]
        assert frame["time_nanoseconds"] == first and frame["bodies"][0]["position_meters"][2] == segment[0][1]
        reader.stdin.close()
        assert reader.wait() == 0


if __name__ == "__main__":
    check_window(*sys.argv[1:])
