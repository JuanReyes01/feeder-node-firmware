#include "peer_liveness.h"

void peer_liveness_init(peer_liveness_t *pl)
{
    pl->have_contact = false;
    pl->last_contact_us = 0;
}

void peer_liveness_mark_contact(peer_liveness_t *pl, int64_t now_us)
{
    pl->have_contact = true;
    pl->last_contact_us = now_us;
}

bool peer_liveness_is_alive(const peer_liveness_t *pl, int64_t now_us)
{
    if (!pl->have_contact) {
        return false;
    }
    return (now_us - pl->last_contact_us) < PEER_LIVENESS_TIMEOUT_US;
}
