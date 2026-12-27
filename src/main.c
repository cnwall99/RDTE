#include <stdio.h>
#include <stdlib.h>
#include "ShMem.h"

int main(int argc, char** argv)
{
    int a = argc; char* b = *argv;
    int THE_CAT = openCat();
    printf("SHMEM OPEN\n");
    if(system("ls -lh /dev/shm") != 0)
        printf( "ls failed\n");
    closeCat();
    printf("SHMEM CLOSED\n");
    if(system("ls -lh /dev/shm") != 0)
    printf( "ls failed\n");

}