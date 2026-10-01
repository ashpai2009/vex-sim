#!/bin/bash
# Double-click in Finder to add a CAD robot without editing simulator source.
exec "$(dirname "$0")/sim" studio "$@"
