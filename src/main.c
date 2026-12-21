
#include <tamtypes.h>
#include <kernel.h>
#include <libpad.h>

static unsigned char padBuf[256] __attribute__((aligned(64)));
static struct padButtonStatus pad;

int main(int argc, char *argv[])
{
    int state;
    int opened = 0;

    (void)argc;
    (void)argv;

    padInit(0);
    padPortOpen(0, 0, padBuf);

    while (1)
    {
        state = padGetState(0, 0);

        if (state == PAD_STATE_STABLE)
        {
            opened = 1;
        }

        if (opened)
        {
            if (padRead(0, 0, &pad) > 0)
            {
                /* X: saltar */
                if ((pad.btns & PAD_CROSS) == 0)
                {
                    /* Salto */
                }

                /* O: agacharse */
                if ((pad.btns & PAD_CIRCLE) == 0)
                {
                    /* Agacharse */
                }

                /* R1: disparar */
                if ((pad.btns & PAD_R1) == 0)
                {
                    /* Disparo */
                }

                /* Cruceta derecha: arma 2 */
                if ((pad.btns & PAD_RIGHT) == 0)
                {
                    /* Karambit */
                }

                /* Cruceta izquierda: arma 1 */
                if ((pad.btns & PAD_LEFT) == 0)
                {
                    /* Desert Eagle */
                }
            }
        }

        nopdelay();
    }

    return 0;
}
