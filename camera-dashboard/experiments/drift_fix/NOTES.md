# Corner drift fix (unfinished prototype, not wired into video_to_mission.py)
Test video: phone walk, 98.5 s, three corridors with two right turns (~33-39 s, ~57-59 s), another right turn at ~94.6 s.
Problem: the map scale jumps at every corner (apparent speed 8 -> 1.6 -> 0.2 m/s with the old pipeline at 66 deg).
- Lens: straight-edge fit peaks at 56-59 deg HFOV, tracking error is lowest near 60-61 (66 is wrong).
- cache2.py VIDEO HFOV: tracks at half frame rate, saves all segments to s_HFOV.pkl.
- fl.py PKL: matches the floor between keyframes to get step / camera height. Good in corridors 1 and 3
  (about 0.8-1.0 heights/s), unreliable in corridor 2 (needs the vertical from man.py instead of its grid search).
- man.py: finds vertical and wall direction per keyframe from edges (reads s_61.pkl). Stable to a few degrees.
To do: 1) vertical from man.py into fl.py; 2) smooth the height curve; 3) rescale steps and dense points by it;
4) level each corridor; 5) join broken segments (rotation from the gap frames); 6) add a corner-drift test.
