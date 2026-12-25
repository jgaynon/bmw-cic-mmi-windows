/* Getting the CIC's USB back when it hangs (usb_recover_qnx.c): logs of the EHCI controller's state,
 * switching the port off and on, and stopping and starting io-usb. Off QNX: stubs that fail. */
#ifndef CIC_USB_RECOVER_QNX_H
#define CIC_USB_RECOVER_QNX_H

/* One log line with the EHCI controller's PCI status, command, status and port registers. Only reads. */
void cp_ehci_log(const char *when);

/* With logs on: the controller's list of bulk and control queues, twice, 20 ms apart. Only reads. */
void cp_ehci_log_queues(void);

/* A bulk OUT queue whose transfer has not completed, as the EHCI controller runs it: its queue head's overlay (EHCI
 * 1.0 3.6, token 3.5.3) read CP_EHCI_OUT_READS times about 1 ms apart, and every other queue head of the
 * asynchronous schedule with it. Counts are of those reads. Only reads; meant for before anything is aborted. */
#define CP_EHCI_OUT_READS 20
struct cp_ehci_out_state {
    int found;                  /* the queue head of that device and endpoint is in the schedule */
    unsigned reads;             /* reads that found it */
    unsigned active;            /* the overlay's transfer active (0x80) */
    unsigned halted;            /* halted (0x40) */
    unsigned xact;              /* XactErr (0x08) set: a transaction got no valid handshake */
    unsigned failed;            /* active with CERR below 3: the last transaction got no valid handshake */
    unsigned nak;               /* active, CERR 3 and the ping state set: the last answer was NAK or NYET */
    unsigned queued;            /* not active, not halted, the next qTD active: a transfer the controller has not
                                   loaded */
    unsigned other_queued;      /* the most reads in which one other queue head showed that */
    unsigned moved;             /* the bytes left changed from the read before */
    int async_moved;            /* ASYNCLISTADDR changed between the reads */
    int toggle;                 /* the data toggle of the next packet (overlay dt), -1 if not read */
    int left;                   /* bytes left in the overlay, -1 if not read */
    unsigned caps, token, alt;  /* the last read's endpoint characteristics, overlay token, alternate next qTD */
};
/* dev: the USB address, ep: the endpoint number. 0 when found, -1 (s->found 0) when not. */
int cp_ehci_out_state(unsigned dev, unsigned ep, struct cp_ehci_out_state *s);

/* One log line or three: ASYNCLISTADDR read 64 times over about 8 ms (how many values it took), the PCI revision,
 * the ports (PORTSC with the line state), and the queue head it pointed at last with the one before it in the ring
 * (dwords 0-11). Shows whether the controller walks its asynchronous schedule. Only reads. */
void cp_ehci_log_async(const char *when);

/* Something on an EHCI-owned port: 1, nothing: 0, not known: -1. */
int cp_ehci_connected(void);

/* Any EHCI port handed to a companion OHCI controller (PORT_OWNER): 1, none: 0, not known: -1. */
int cp_ehci_port_owned(void);

/* An EHCI-owned port with a device on it that is enabled and powered, with no over-current (PORTSC connected,
 * enabled and power set): 1, none: 0, not known: -1. */
int cp_ehci_port_live(void);

/* The controller no longer walks its asynchronous list (a doorbell of io-usb's stays unanswered) or has halted: no
 * device works, and a replugged phone ends at full speed or is not seen. 1, 0 = not seen (a hang shows it only once
 * io-usb has closed a queue), -1 = not known. Only reads. */
int cp_ehci_stuck(void);

/* Takes the power from the EHCI ports with something on them for 1 s: io-usb should report the phone removed and
 * then inserted. Meanwhile, a controller that no longer walks its asynchronous list is reset (its lists and ports stay),
 * and with cp_ehci_stuck() the ports handed to a companion controller are taken back too. If that reset does not help,
 * and always with full, the controller and its ports get a full reset, as when io-usb loads devu-ehci.so (its lists
 * stay); with full every port handed to a companion is taken back. Nothing may be attached.
 * 0 = switched off and on, 1 = nothing is on an EHCI port (nothing switched), -1 = not possible. */
int cp_ehci_port_cycle(int full);

/* EHCI ports whose power the controller cut for an over-current (PORTSC over-current change set, power off) that is
 * over now. io-usb does not switch them on again and reports no removal: the port stays without power, so no
 * charging and no replug seen, until the CIC restarts. Only reads: 1 = such a port, 0 = none, -1 = not known. */
int cp_ehci_overcurrent_off(void);
/* Switches those ports on again. 1 = a port is powered again, 0 = none needed it, -1 = not known. */
int cp_ehci_overcurrent_repower(void);

/* Ends io-usb (SIGKILL, with the controllers' interrupts and bus mastering off) if it runs, and resets the
 * controllers. 0 = it is gone and they are quiet, -1 = it was left running (also when cp_iousb_startable() found no
 * way to start it again), -2 = killed, but it is not gone yet or a controller did not reset: call it again later.
 * Every connection to io-usb in this process is dead after it: disconnect them before cp_iousb_start(). */
int cp_iousb_stop(void);
/* Whether io-usb could be started again: spawns it held (stopped before its first instruction) each way
 * cp_iousb_start() knows, ends the first that loads and remembers that way. 0, or -1 (each failure logged). */
int cp_iousb_startable(void);
/* Starts io-usb as the CIC's starter does, the way cp_iousb_startable() found first, and waits for its name; one that
 * ends before that is followed by the next way. 0, or -1. */
int cp_iousb_start(void);

#endif
