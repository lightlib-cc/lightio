/*
 * abi_tag.c — the program tests/abi_tag.sh links to check the ABI tag of
 * <lightio/version.h>. Built with this tree's headers, it links with this
 * tree's liblightio.a; built with a version.h of another minor version, or
 * linked with a liblightio.a built from one, it must not. It is linked,
 * never run, though it would only return 0.
 */

#include <lightio/lightio.h>

int main(int argc, char **argv, char **envp) {
    (void)argc;
    (void)argv;
    (void)envp;
    lio_loop_destroy(NULL);   /* a call of lightio's, which ignores NULL */
    return 0;
}
