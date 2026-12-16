/* elib_pid_tree.c - internal PID tree helpers */
#include "elib_pid_internal.h"

void elib_pid_tree_attach(elib_pid_t *parent, elib_pid_t *child)
{
    elib_pid_t *tail;

    child->parent = parent;
    child->next_sibling = NULL;

    if (parent->first_child == NULL) {
        parent->first_child = child;
        return;
    }

    tail = parent->first_child;
    while (tail->next_sibling != NULL) {
        tail = tail->next_sibling;
    }
    tail->next_sibling = child;
}

void elib_pid_tree_detach(elib_pid_t *pid)
{
    elib_pid_t *parent = pid->parent;
    elib_pid_t **link;

    if (parent == NULL) {
        pid->next_sibling = NULL;
        return;
    }

    link = &parent->first_child;
    while (*link != NULL && *link != pid) {
        link = &(*link)->next_sibling;
    }
    if (*link == pid) {
        *link = pid->next_sibling;
    }

    pid->parent = NULL;
    pid->next_sibling = NULL;
}

void elib_pid_tree_clear_children(elib_pid_t *pid)
{
    elib_pid_t *child = pid->first_child;

    while (child != NULL) {
        elib_pid_t *next = child->next_sibling;

        child->parent = NULL;
        child->next_sibling = NULL;
        child->has_output = 0u;
        child = next;
    }
    pid->first_child = NULL;
}
