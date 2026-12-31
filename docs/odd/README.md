# The ODD of PedSimCity

PedSimCity is described following the ODD protocol, second update (Grimm et al., 2020, *JASSS*
23(2):7): a complete ODD for the core, and a delta-ODD for each module, stating only what the module
adds to or changes in the model it builds on.

| ODD | describes | builds on | PDF |
|---|---|---|---|
| [`core.md`](core.md) | the street network and urban elements, cognitive maps, route choice, movement, a day of trips | | [`pdf/core.pdf`](pdf/core.pdf) |
| [`activity.md`](activity.md) | a census population, daily programmes, destination choice, mode choice | core | [`pdf/activity.pdf`](pdf/activity.pdf) |
| [`night.md`](night.md) | walking after dark: lighting, parks and water, enclosure, empty streets; women and men | activity | [`pdf/night.pdf`](pdf/night.pdf) |
| [`cityimage.md`](cityimage.md) | landmarks, regions and barriers in route choice; the route choice studies | core | [`pdf/cityimage.pdf`](pdf/cityimage.pdf) |
| [`empirical.md`](empirical.md) | agents whose route choice is drawn from survey clusters | core, cityImage | [`pdf/empirical.pdf`](pdf/empirical.pdf) |

The learning module is not described yet.

The Markdown files are the source; `python build.py` rebuilds the PDFs (pandoc, and a headless Edge
or Chrome to print them). An ODD describes the code as it is: a change to what a module does
changes its ODD in the same commit.
