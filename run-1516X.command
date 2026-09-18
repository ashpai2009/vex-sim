#!/bin/bash
# Double-click in Finder to build and drive the actual 1516X robot.
# From a terminal the shorter ./sim does the same thing, with subcommands.
exec "$(dirname "$0")/sim" run "$@"
