# Sourced by both Jazzy builds. The window determines C++ array dimensions.
case "${VIO_WINDOW:-10}" in
    10) suffix="" ;;
    8) suffix="-w8" ;;
    *) echo "VIO_WINDOW must be 8 or 10" >&2; exit 2 ;;
esac
