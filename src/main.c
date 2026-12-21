int main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    SifInitRpc(0);

    // Inicializar gráficos
    gsGlobal = gsKit_init_global();

    if (gsGlobal == NULL)
        return -1;

    gsGlobal->Mode = GS_MODE_NTSC;
    gsGlobal->PSM = GS_PSM_CT24;
    gsGlobal->PSMZ = GS_PSMZ_16;

    // Inicializar DMA
    dmaKit_init(
        D_CTRL_RELE_OFF,
        D_CTRL_MFD_OFF,
        D_CTRL_STS_UNSPEC,
        D_CTRL_STD_OFF,
        D_CTRL_RCYC_8,
        1 << DMA_CHANNEL_GIF
    );

    dmaKit_chan_init(DMA_CHANNEL_GIF);

    // Inicializar pantalla
    gsKit_init_screen(gsGlobal);
    gsKit_mode_switch(gsGlobal, GS_ONESHOT);

    // Inicializar mando
    padInit(0);
    padPortOpen(0, 0, padBuf);

    reset_player();

    while (1) {
        update_pad();
        update_physics();

        gsKit_clear(
            gsGlobal,
            GS_SETREG_RGBA(15, 20, 30, 0x80)
        );

        draw_world();
        draw_crosshair();
        draw_weapon();
        draw_hud();

        gsKit_queue_exec(gsGlobal);
        gsKit_sync_flip(gsGlobal);
    }

    return 0;
}
