/* MCMEMx, MCATTx and MCIOx values for one socket. */
struct pxa2xx_mcxx_timing {
	u32 mcmem;
	u32 mcatt;
	u32 mcio;
};

int pxa2xx_drv_pcmcia_add_one(struct soc_pcmcia_socket *skt);
void pxa2xx_drv_pcmcia_ops(struct pcmcia_low_level *ops);
void pxa2xx_configure_sockets(struct device *dev, struct pcmcia_low_level *ops);
int pxa2xx_pcmcia_set_timing_min(struct soc_pcmcia_socket *skt,
				 const struct pxa2xx_mcxx_timing *floor,
				 unsigned long floor_clk_hz);
