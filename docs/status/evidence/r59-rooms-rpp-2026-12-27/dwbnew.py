"""The present DWB settings on the enlarged two-room map, from slightly different starts."""
import rppdoor as r
TIAGO = dict(vmin=-.1, sim=1.5, aw=.4, nv=12, nw=16)
for name, radius, start, goal, cfg in (
        ('stretch', .34, (.95, -.98, 1.571), (1.029, 3.95), {}),
        ('tiago', .33, (.23, 0., 0.), (.45, 3.23), TIAGO),
        ('tiago shifted', .33, (.23, .2, .3), (.45, 3.23), TIAGO)):
    for inflation in (.55, .75):
        r.costmap(radius, inflation)
        print(name, 'inflation %.2f:' % inflation, r.dwb.run(cfg, start, goal, T=90)[0], flush=True)
