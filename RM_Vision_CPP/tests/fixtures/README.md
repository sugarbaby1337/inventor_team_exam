# Test fixtures

`rm_auto_aim_sample_red.png` is unmodified `armor_detector/docs/raw.png` from
[chenjunnn/rm_auto_aim](https://github.com/chenjunnn/rm_auto_aim) at commit
`f244d0e296327d73171311ec50bf5f88856077b1`. It is included under the MIT License
(see `LICENSE-rm_auto_aim.txt`) as a real-camera regression sample: its overexposed
red LED cores have low mean saturation, so a contour-mean colour check wrongly rejects
it while per-pixel HSV fraction verification accepts it.
