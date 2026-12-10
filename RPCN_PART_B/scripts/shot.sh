#!/bin/bash
# screenshot of the virtual screen -> /results/<name>.png
xwd -root -display :1 | convert xwd:- /results/${1:-screen}.png
