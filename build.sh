cd "$(dirname "$0")"

gcc -Wall -Wextra -Wno-unused-variable src/ShMem.c src/main.c -o build/test
