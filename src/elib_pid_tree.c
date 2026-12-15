/* elib_pid_tree.c - generic control node and tree topology */
#include "elib_pid.h"

static void link_child(elib_ctrl_node_t *parent, elib_ctrl_node_t *child)
{
    child->parent = parent;
    child->next_sibling = NULL;

    if (parent->first_child == NULL) {
        parent->first_child = child;
        return;
    }

    {
        elib_ctrl_node_t *tail = parent->first_child;

        while (tail->next_sibling != NULL) {
            tail = tail->next_sibling;
        }
        tail->next_sibling = child;
    }
}

elib_pid_err_t elib_ctrl_init(elib_ctrl_node_t *node,
                              elib_ctrl_compute_fn compute,
                              void *ctx)
{
    if (node == NULL || compute == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    node->setpoint = (elib_pid_val_t)0;
    node->last_output = (elib_pid_val_t)0;
    node->saturated = (int8_t)0;
    node->has_output = 0u;
    node->requires_parent = 1u;
    node->parent = NULL;
    node->first_child = NULL;
    node->next_sibling = NULL;
    node->compute = compute;
    node->ctx = ctx;

    return ELIB_PID_OK;
}

elib_pid_err_t elib_ctrl_attach(elib_ctrl_node_t *parent,
                                elib_ctrl_node_t *child)
{
    elib_ctrl_node_t *p;

    if (parent == NULL || child == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (parent == child) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (parent->compute == NULL || child->compute == NULL) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (child->parent != NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    for (p = parent; p != NULL; p = p->parent) {
        if (p == child) {
            return ELIB_PID_ERR_INVALID_PARAM;   /* cycle */
        }
    }

    link_child(parent, child);
    return ELIB_PID_OK;
}

elib_pid_err_t elib_ctrl_detach(elib_ctrl_node_t *child)
{
    elib_ctrl_node_t *parent;
    elib_ctrl_node_t **link;

    if (child == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    parent = child->parent;
    if (parent == NULL) {
        return ELIB_PID_OK;
    }

    link = &parent->first_child;
    while (*link != NULL && *link != child) {
        link = &(*link)->next_sibling;
    }
    if (*link == NULL) {
        child->parent = NULL;
        child->next_sibling = NULL;
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    *link = child->next_sibling;
    child->parent = NULL;
    child->next_sibling = NULL;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_ctrl_splice_out(elib_ctrl_node_t *node)
{
    elib_ctrl_node_t *parent;
    elib_ctrl_node_t *children;
    elib_pid_err_t rc;

    if (node == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    parent = node->parent;
    if (parent != NULL) {
        rc = elib_ctrl_detach(node);
        if (rc != ELIB_PID_OK) {
            return rc;
        }
    }

    children = node->first_child;
    node->first_child = NULL;

    while (children != NULL) {
        elib_ctrl_node_t *next = children->next_sibling;

        children->next_sibling = NULL;
        children->parent = NULL;
        if (parent != NULL) {
            link_child(parent, children);
        }
        children = next;
    }

    return ELIB_PID_OK;
}

elib_pid_err_t elib_ctrl_set_setpoint(elib_ctrl_node_t *node,
                                      elib_pid_val_t sp)
{
    if (node == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (node->compute == NULL) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (node->parent != NULL) {
        return ELIB_PID_ERR_NOT_ROOT;
    }

    node->setpoint = sp;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_ctrl_compute(elib_ctrl_node_t *node,
                                 elib_pid_val_t measurement,
                                 elib_pid_val_t *output)
{
    elib_pid_val_t setpoint;
    elib_pid_err_t rc;

    if (node == NULL || output == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (node->compute == NULL) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    if (node->parent != NULL && node->requires_parent != 0u &&
        node->parent->has_output == 0u) {
        node->has_output = 0u;
        node->saturated = (int8_t)0;
        return ELIB_PID_ERR_NOT_READY;
    }

    setpoint = (node->parent != NULL) ? node->parent->last_output
                                      : node->setpoint;

    node->saturated = (int8_t)0;
    rc = node->compute(node, setpoint, measurement, output);
    if (rc != ELIB_PID_OK) {
        node->has_output = 0u;
        node->saturated = (int8_t)0;
        return rc;
    }

    node->last_output = *output;
    node->has_output = 1u;
    return ELIB_PID_OK;
}
