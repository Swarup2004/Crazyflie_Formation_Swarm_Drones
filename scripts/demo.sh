#!/bin/zsh
# Founder's Day demo: press Enter to run the short low show (line, triangle at 0.8 m),
# then type yes at the show's own prompt. After each run it waits for Enter again.
# Ctrl+C here quits. During flight: SPACE or L = land all, K = cut motors.
cd ~/Edu/Crazyformation || exit 1
PY=~/miniconda3/envs/crazyformation/bin/python
while true; do
  echo
  echo "Drones on their marks, noses along +y, everyone out of the box."
  read "?Press Enter to start the demo (Ctrl+C to quit) "
  $PY -m scripts.run_show --real --only cf1 cf2 cf3 --sequence short --hold 5
done
