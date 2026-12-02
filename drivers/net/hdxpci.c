// SPDX-License-Identifier: GPL-2.0
/*
 * hdxpci: Ethernet over PCI between the host of a Polycom HDX (MPC8343E)
 * and one of its TI DM6467 ("DaVinci HD") video processors running TI's
 * software stack (Linux 2.6.18 with the matching hdxpci.ko on the ARM).
 *
 * The link is two rings of 256 slots of 2 KiB, one per direction, each one
 * in the memory of its reader, so that the PCI bus only carries posted
 * writes: frames to the DaVinci go into its DDR through BAR4, frames from
 * the DaVinci come into a coherent buffer in host RAM that the DaVinci
 * reaches through its outbound PCI windows.  The producer and consumer
 * indices live, likewise, in the memory of whoever reads them.
 *
 * Doorbells: SOFT_INT0 of the DM6467's PCI module to the ARM, SOFT_INT1
 * (with the host interrupt enable) back to the host on INTA.  Both sides
 * also poll, so the link works even if INTA is not wired.
 *
 * Layout and protocol: docs/hdx-fisico/diseno-drivers/33 of the HDX project.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/pci.h>
#include <linux/remoteproc/dm6467.h>
#include <linux/timer.h>

#include "hdxpci_copy.h"

static unsigned int poll_ms;
module_param(poll_ms, uint, 0444);
MODULE_PARM_DESC(poll_ms, "polling period in ms (default: 20 with an IRQ, 4 without)");

/*
 * El sondeo en reposo.  Sin la INTA el temporizador corre cada 4 ms (un tick)
 * por enlace, haya tráfico o no.  Si el DaVinci no mandó nada en idle_after_ms
 * (y la cola de envío no está frenada) se mira cada idle_poll_ms, el ritmo del
 * respaldo cuando la INTA llega.  La primera trama que aparece vuelve al ritmo
 * rápido: sólo esa espera hasta idle_poll_ms.  El envío hacia el DaVinci no
 * depende de este temporizador (su aviso es el doorbell).
 */
static unsigned int idle_poll_ms = 20;
module_param(idle_poll_ms, uint, 0644);
MODULE_PARM_DESC(idle_poll_ms, "con el DaVinci callado, cada cuánto se mira su anillo, en ms (0: siempre al ritmo de poll_ms, como antes)");

static unsigned int idle_after_ms = 200;
module_param(idle_after_ms, uint, 0644);
MODULE_PARM_DESC(idle_after_ms, "cuánto tiene que estar callado el DaVinci para pasar a idle_poll_ms, en ms");

#define HP_VERSION	1
#define HP_NSLOTS	256
#define HP_SLOT_SIZE	2048
#define HP_SLOT_HDR	8		/* le32 len, le32 flags */
#define HP_MAX_FRAME	(HP_SLOT_SIZE - HP_SLOT_HDR)
#define HP_RING		0x1000		/* the ring, after the control page */
#define HP_HOST_LEN	(HP_RING + HP_NSLOTS * HP_SLOT_SIZE)

/* DMCTL: in the DaVinci's DDR (DM6467_LINK_BASE), written by the host only */
#define DMC_MAGIC	0x000
#define DMC_MAGIC_VAL	0x48504349
#define DMC_VERSION	0x004
#define DMC_IDX		0x008
#define DMC_NSLOTS	0x00c
#define DMC_SLOT_SIZE	0x010
#define DMC_HOST_BUS	0x014
#define DMC_HOST_LEN	0x018
#define DMC_MTU		0x01c
#define DMC_PPC_MAC	0x020
#define DMC_DM_MAC	0x028
#define DMC_HOST_UP	0x040
#define DMC_H2D_PROD	0x080
#define DMC_D2H_CONS	0x0c0
#define DMC_H2D_STOP	0x100

/* HOSTBUF: in host RAM, written by the DaVinci only */
#define HB_MAGIC	0x000
#define HB_MAGIC_VAL	0x48504344
#define HB_VERSION	0x004
#define HB_DM_UP	0x008
#define HB_D2H_PROD	0x080
#define HB_H2D_CONS	0x0c0
#define HB_D2H_STOP	0x100

#define HP_IRQ		DM6467_SOFT_INT(1)	/* DaVinci -> host */
#define HP_DOORBELL	DM6467_SOFT_INT(0)	/* host -> DaVinci */

struct hdxpci {
	struct net_device *ndev;
	struct dm6467_link *l;
	struct napi_struct napi;
	struct timer_list timer;
	unsigned long period;
	void *hb;			/* HOSTBUF */
	dma_addr_t hb_dma;
	u32 h2d_prod;
	u32 d2h_cons;
	bool irq;
	bool slow;			/* el temporizador está en idle_poll_ms */
	unsigned long active;		/* jiffies de la última vez que hubo algo */
};

static u32 hb_rd(struct hdxpci *hp, unsigned int off)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(hp->hb + off)));
}

static void dmc_wr(struct hdxpci *hp, unsigned int off, u32 v)
{
	iowrite32(v, hp->l->link + off);
}

static void hdxpci_doorbell(struct hdxpci *hp)
{
	iowrite32(HP_DOORBELL, hp->l->pci_regs + DM6467_PCISTATSET);
}

static u32 hdxpci_h2d_room(struct hdxpci *hp)
{
	return HP_NSLOTS - (hp->h2d_prod - hb_rd(hp, HB_H2D_CONS));
}

static bool hdxpci_rx_pending(struct hdxpci *hp)
{
	return hb_rd(hp, HB_D2H_PROD) != hp->d2h_cons;
}

static void hdxpci_check_link(struct hdxpci *hp)
{
	bool up = hb_rd(hp, HB_MAGIC) == HB_MAGIC_VAL &&
		  hb_rd(hp, HB_VERSION) == HP_VERSION && hb_rd(hp, HB_DM_UP);

	if (up && !netif_carrier_ok(hp->ndev))
		netif_carrier_on(hp->ndev);
	else if (!up && netif_carrier_ok(hp->ndev))
		netif_carrier_off(hp->ndev);
}

/* Room again in the ring to the DaVinci */
static void hdxpci_tx_wake(struct hdxpci *hp)
{
	if (netif_queue_stopped(hp->ndev) && hdxpci_h2d_room(hp)) {
		dmc_wr(hp, DMC_H2D_STOP, 0);
		netif_wake_queue(hp->ndev);
	}
}

/* La cola se frena: el que la suelta es el temporizador, que no espere el ritmo lento */
static void hdxpci_stop_queue(struct hdxpci *hp)
{
	netif_stop_queue(hp->ndev);
	if (READ_ONCE(hp->slow)) {
		WRITE_ONCE(hp->slow, false);
		mod_timer(&hp->timer, jiffies + 1);
	}
}

static netdev_tx_t hdxpci_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct hdxpci *hp = netdev_priv(ndev);
	void __iomem *slot;
	unsigned int len = skb->len;

	if (!netif_carrier_ok(ndev) || len > HP_MAX_FRAME || skb_linearize(skb)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	if (!hdxpci_h2d_room(hp)) {
		hdxpci_stop_queue(hp);
		return NETDEV_TX_BUSY;
	}

	slot = hp->l->link + HP_RING + (hp->h2d_prod % HP_NSLOTS) * HP_SLOT_SIZE;
	hdxpci_copy_toio(slot + HP_SLOT_HDR, skb->data, len);
	iowrite32(len, slot);
	iowrite32(0, slot + 4);
	hp->h2d_prod++;
	wmb();			/* the frame before the index */
	dmc_wr(hp, DMC_H2D_PROD, hp->h2d_prod);
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += len;

	if (!hdxpci_h2d_room(hp)) {
		hdxpci_stop_queue(hp);
		dmc_wr(hp, DMC_H2D_STOP, 1);
		/* flush the flag: the DaVinci either sees it or has consumed */
		ioread32(hp->l->link + DMC_H2D_STOP);
		hdxpci_tx_wake(hp);
	}
	if (!netdev_xmit_more() || netif_queue_stopped(ndev))
		hdxpci_doorbell(hp);
	dev_consume_skb_any(skb);
	return NETDEV_TX_OK;
}

static int hdxpci_poll(struct napi_struct *napi, int budget)
{
	struct hdxpci *hp = container_of(napi, struct hdxpci, napi);
	struct net_device *ndev = hp->ndev;
	u32 prod = hb_rd(hp, HB_D2H_PROD);
	int done = 0;

	dma_rmb();		/* the index before the frames */
	while (done < budget && hp->d2h_cons != prod) {
		u8 *slot = hp->hb + HP_RING + (hp->d2h_cons % HP_NSLOTS) * HP_SLOT_SIZE;
		u32 len = le32_to_cpu(*(__le32 *)slot);
		struct sk_buff *skb = NULL;

		if (len >= ETH_HLEN && len <= HP_MAX_FRAME)
			skb = napi_alloc_skb(napi, len);
		if (len < ETH_HLEN || len > HP_MAX_FRAME) {
			ndev->stats.rx_length_errors++;
			ndev->stats.rx_errors++;
		} else if (!skb) {
			ndev->stats.rx_dropped++;
		} else {
			skb_put_data(skb, slot + HP_SLOT_HDR, len);
			skb->protocol = eth_type_trans(skb, ndev);
			ndev->stats.rx_packets++;
			ndev->stats.rx_bytes += len;
			napi_gro_receive(napi, skb);
		}
		hp->d2h_cons++;
		done++;
		if (hp->d2h_cons == prod) {
			prod = hb_rd(hp, HB_D2H_PROD);
			dma_rmb();
		}
	}
	if (done) {
		dmc_wr(hp, DMC_D2H_CONS, hp->d2h_cons);
		if (hb_rd(hp, HB_D2H_STOP))
			hdxpci_doorbell(hp);
	}
	hdxpci_tx_wake(hp);

	if (done < budget && napi_complete_done(napi, done)) {
		if (hp->irq) {
			iowrite32(HP_IRQ, hp->l->pci_regs + DM6467_PCIHINTSET);
			/* flush: and the DaVinci's earlier writes to host RAM */
			ioread32(hp->l->pci_regs + DM6467_PCIHINTCLR);
		}
		if (hdxpci_rx_pending(hp))
			napi_schedule(napi);
	}
	return done;
}

/*
 * INTA may be shared: PCIHINTCLR reads the status AND the enable, so it
 * tells whether this DM6467 is asserting it.  It stays masked while NAPI
 * runs.
 */
static irqreturn_t hdxpci_interrupt(int irq, void *data)
{
	struct hdxpci *hp = data;
	void __iomem *regs = hp->l->pci_regs;

	if (!(ioread32(regs + DM6467_PCIHINTCLR) & HP_IRQ))
		return IRQ_NONE;
	iowrite32(HP_IRQ, regs + DM6467_PCIHINTCLR);
	iowrite32(HP_IRQ, regs + DM6467_PCISTATCLR);
	napi_schedule(&hp->napi);
	return IRQ_HANDLED;
}

/* The fallback when INTA does not come, and the carrier */
static void hdxpci_timer(struct timer_list *t)
{
	struct hdxpci *hp = from_timer(hp, t, timer);

	unsigned long period = hp->period;
	unsigned long idle = msecs_to_jiffies(READ_ONCE(idle_poll_ms));
	bool stopped = netif_queue_stopped(hp->ndev);
	bool slow;

	hdxpci_check_link(hp);
	if (hdxpci_rx_pending(hp)) {
		hp->active = jiffies;
		napi_schedule(&hp->napi);
	} else if (stopped && hdxpci_h2d_room(hp)) {
		napi_schedule(&hp->napi);
	}
	slow = idle > period && !stopped &&
	       time_after(jiffies, hp->active + msecs_to_jiffies(READ_ONCE(idle_after_ms)));
	WRITE_ONCE(hp->slow, slow);
	/* la cola pudo frenarse entre la cuenta y la marca: ver hdxpci_stop_queue() */
	if (slow && !netif_queue_stopped(hp->ndev))
		period = idle;
	mod_timer(&hp->timer, jiffies + period);
}

static int hdxpci_open(struct net_device *ndev)
{
	struct hdxpci *hp = netdev_priv(ndev);

	napi_enable(&hp->napi);
	netif_carrier_off(ndev);
	dmc_wr(hp, DMC_MTU, ndev->mtu);
	dmc_wr(hp, DMC_HOST_UP, 1);
	if (hp->irq)
		iowrite32(HP_IRQ, hp->l->pci_regs + DM6467_PCIHINTSET);
	hdxpci_doorbell(hp);
	hdxpci_check_link(hp);
	netif_start_queue(ndev);
	hp->active = jiffies;
	hp->slow = false;
	mod_timer(&hp->timer, jiffies + 1);
	return 0;
}

static int hdxpci_stop(struct net_device *ndev)
{
	struct hdxpci *hp = netdev_priv(ndev);

	timer_delete_sync(&hp->timer);
	hp->slow = false;		/* nadie lo vuelve a armar */
	netif_stop_queue(ndev);
	dmc_wr(hp, DMC_HOST_UP, 0);
	dmc_wr(hp, DMC_H2D_STOP, 0);
	hdxpci_doorbell(hp);
	napi_disable(&hp->napi);
	netif_carrier_off(ndev);
	return 0;
}

static int hdxpci_change_mtu(struct net_device *ndev, int mtu)
{
	struct hdxpci *hp = netdev_priv(ndev);

	WRITE_ONCE(ndev->mtu, mtu);
	dmc_wr(hp, DMC_MTU, mtu);
	return 0;
}

static const struct net_device_ops hdxpci_netdev_ops = {
	.ndo_open = hdxpci_open,
	.ndo_stop = hdxpci_stop,
	.ndo_start_xmit = hdxpci_xmit,
	.ndo_change_mtu = hdxpci_change_mtu,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_set_mac_address = eth_mac_addr,
};

static void hdxpci_get_drvinfo(struct net_device *ndev, struct ethtool_drvinfo *info)
{
	struct hdxpci *hp = netdev_priv(ndev);

	strscpy(info->driver, KBUILD_MODNAME, sizeof(info->driver));
	strscpy(info->bus_info, pci_name(hp->l->pdev), sizeof(info->bus_info));
}

static const struct ethtool_ops hdxpci_ethtool_ops = {
	.get_drvinfo = hdxpci_get_drvinfo,
	.get_link = ethtool_op_get_link,
};

/* The control page in the DaVinci's DDR: everything, then the magic */
static void hdxpci_publish(struct hdxpci *hp)
{
	void __iomem *c = hp->l->link;
	u8 mac[ETH_ALEN] = { 0x02, 0x48, 0x44, 0x58, hp->l->idx, 0x02 };

	dmc_wr(hp, DMC_MAGIC, 0);
	wmb();			/* not valid before the rest is rewritten */
	memset_io(c + DMC_VERSION, 0, SZ_4K - DMC_VERSION);
	dmc_wr(hp, DMC_VERSION, HP_VERSION);
	dmc_wr(hp, DMC_IDX, hp->l->idx);
	dmc_wr(hp, DMC_NSLOTS, HP_NSLOTS);
	dmc_wr(hp, DMC_SLOT_SIZE, HP_SLOT_SIZE);
	dmc_wr(hp, DMC_HOST_BUS, lower_32_bits(hp->hb_dma));
	dmc_wr(hp, DMC_HOST_LEN, HP_HOST_LEN);
	dmc_wr(hp, DMC_MTU, hp->ndev->mtu);
	memcpy_toio(c + DMC_PPC_MAC, hp->ndev->dev_addr, ETH_ALEN);
	memcpy_toio(c + DMC_DM_MAC, mac, ETH_ALEN);
	wmb();			/* everything before the magic */
	dmc_wr(hp, DMC_MAGIC, DMC_MAGIC_VAL);
	hdxpci_doorbell(hp);
}

static int hdxpci_probe(struct auxiliary_device *adev,
			const struct auxiliary_device_id *id)
{
	struct dm6467_link *l = to_dm6467_link(adev);
	struct device *dev = &adev->dev;
	u8 mac[ETH_ALEN] = { 0x02, 0x48, 0x44, 0x58, l->idx, 0x01 };
	struct net_device *ndev;
	struct hdxpci *hp;
	int ret;

	ndev = alloc_etherdev(sizeof(*hp));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, dev);
	snprintf(ndev->name, IFNAMSIZ, "hdxpci%d", l->idx);
	hp = netdev_priv(ndev);
	hp->ndev = ndev;
	hp->l = l;

	/* the DaVinci reaches host RAM 1:1 through its outbound windows */
	hp->hb = dma_alloc_coherent(&l->pdev->dev, HP_HOST_LEN, &hp->hb_dma, GFP_KERNEL);
	if (!hp->hb) {
		ret = -ENOMEM;
		goto err_free;
	}

	eth_hw_addr_set(ndev, mac);
	ndev->netdev_ops = &hdxpci_netdev_ops;
	ndev->ethtool_ops = &hdxpci_ethtool_ops;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = HP_MAX_FRAME - ETH_HLEN;
	netif_napi_add(ndev, &hp->napi, hdxpci_poll);
	timer_setup(&hp->timer, hdxpci_timer, 0);
	netif_carrier_off(ndev);

	hdxpci_publish(hp);

	if (l->irq) {
		ret = request_irq(l->irq, hdxpci_interrupt, IRQF_SHARED, ndev->name, hp);
		if (ret)
			dev_warn(dev, "no IRQ %d (%d): polling\n", l->irq, ret);
		hp->irq = !ret;
	}
	hp->period = max(1UL, msecs_to_jiffies(poll_ms ?: hp->irq ? 20 : 4));

	ret = register_netdev(ndev);
	if (ret)
		goto err_irq;
	auxiliary_set_drvdata(adev, hp);
	netdev_info(ndev, "link to DM6467 #%d, %s\n", l->idx,
		    hp->irq ? "INTA + polling" : "polling");
	return 0;

err_irq:
	if (hp->irq)
		free_irq(l->irq, hp);
	dmc_wr(hp, DMC_MAGIC, 0);
	netif_napi_del(&hp->napi);
	dma_free_coherent(&l->pdev->dev, HP_HOST_LEN, hp->hb, hp->hb_dma);
err_free:
	free_netdev(ndev);
	return ret;
}

static void hdxpci_remove(struct auxiliary_device *adev)
{
	struct hdxpci *hp = auxiliary_get_drvdata(adev);
	struct dm6467_link *l = hp->l;
	int i;

	unregister_netdev(hp->ndev);
	if (hp->irq) {
		iowrite32(HP_IRQ, l->pci_regs + DM6467_PCIHINTCLR);
		free_irq(l->irq, hp);
	}
	dmc_wr(hp, DMC_MAGIC, 0);
	ioread32(l->link + DMC_MAGIC);
	hdxpci_doorbell(hp);

	/* the DaVinci acknowledges by clearing its magic; until then it writes here */
	msleep(20);
	for (i = 0; i < 50 && hb_rd(hp, HB_MAGIC); i++)
		msleep(20);
	if (hb_rd(hp, HB_MAGIC))
		dev_warn(&adev->dev, "the DM6467 did not let go of the link: leaking its buffer\n");
	else
		dma_free_coherent(&l->pdev->dev, HP_HOST_LEN, hp->hb, hp->hb_dma);
	netif_napi_del(&hp->napi);
	free_netdev(hp->ndev);
}

static const struct auxiliary_device_id hdxpci_id_table[] = {
	{ .name = "dm6467_rproc.hdxpci" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, hdxpci_id_table);

static struct auxiliary_driver hdxpci_driver = {
	.probe = hdxpci_probe,
	.remove = hdxpci_remove,
	.id_table = hdxpci_id_table,
};
module_auxiliary_driver(hdxpci_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Ethernet over PCI to the DM6467s of the Polycom HDX");
