/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_ET516_H
#define _UAPI_LINUX_ET516_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* The request, rounded up to 64 bytes, and the response must fit in this. */
#define ET516_BUFFER_SIZE	(2U * 1024U * 1024U)

/**
 * struct et516_exchange - one message for the secure app
 * @request: address of the request, which the app may change
 * @response: address of the response; the app also reads its first content
 * @request_size: size of the request in bytes
 * @response_size: size of the response in bytes
 */
struct et516_exchange {
	__aligned_u64 request;
	__aligned_u64 response;
	__u32 request_size;
	__u32 response_size;
};

/* Send a message to the secure app and get its response. */
#define ET516_IOC_EXCHANGE	_IOWR(0xBC, 0x00, struct et516_exchange)
/* Switch the sensor off (0) or on (1). It is on after open. */
#define ET516_IOC_POWER		_IOW(0xBC, 0x01, __u32)
/*
 * Start (1) or stop (0) to wait for the sensor. poll() reports POLLIN once the
 * sensor has raised its interrupt after the start.
 */
#define ET516_IOC_WAIT		_IOW(0xBC, 0x02, __u32)

#endif
