# Common settings for all scripts. BOARD_IP can be overridden from the environment.
PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BOARD_IP=${BOARD_IP:-192.168.10.141}
BOARD=root@$BOARD_IP
REMOTE_DIR=/userdata
APP=vo
GDB_PORT=${GDB_PORT:-2345}
SSH_OPTS="-o BatchMode=yes -o ConnectTimeout=5"
