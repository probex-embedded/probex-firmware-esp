/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef TUNNEL_SPI_H
#define TUNNEL_SPI_H

#include "tunnel_dispatch.h"

#define PROBEX_SPI_TUNNEL_MAJOR 1U
#define PROBEX_SPI_TUNNEL_MINOR 3U
#define PROBEX_SPI_TRANSFER_HEADER_SIZE 4U

probex_status_t tunnel_spi_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);
/** Report whether an SPI operation is waiting for DMA completion.
 * @return True while a deferred SPI reply is pending.
 */
bool tunnel_spi_deferred(void);
/** Advance a deferred SPI reply.
 * @param[in,out] reply Original response storage.
 * @return PROBER_STATUS_BUSY while active, otherwise the terminal status.
 */
probex_status_t tunnel_spi_poll(tunnel_reply_t *reply);
/** Cancel and release any deferred SPI operation. */
void tunnel_spi_cancel(void);

#endif
