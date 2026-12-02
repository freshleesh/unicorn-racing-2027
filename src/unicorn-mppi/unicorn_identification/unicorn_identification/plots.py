"""The figures of a saved fit (results.json + data.npz); no fitting here."""
import os

import numpy as np
from unicorn_identification import analysis, tyres

FIGURES = ('1_tyres', '2_tyre_residuals', '3_servo', '4_speed', '5_summary')
BLUE, ORANGE, GREEN, GREY = '#1f5fa8', '#d9661f', '#2c8c4a', '#8a8f98'


def window_request(plot, environment):
    """(show a window?, warning). Without a display plot:=true only warns."""
    if not plot:
        return False, None
    if not (environment.get('DISPLAY') or environment.get('WAYLAND_DISPLAY')):
        return False, ('plot requested but there is no DISPLAY: the figures are only saved '
                       'as PNG')
    return True, None


def _pyplot(show):
    import matplotlib
    if not show:
        matplotlib.use('Agg', force=True)
    import matplotlib.pyplot as plt
    return plt


def _truth(results, axle):
    return (results.get('truth') or {}).get('tyres', {}).get(axle)


def _fixed(fit):
    held = [k for k, v in fit['identified'].items() if not v]
    return f'fixed at prior (not identifiable): {", ".join(held)}' if held else \
        'all parameters identified'


def figure_tyres(plt, results, arrays):
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.6), sharey=True)
    grid = arrays['alpha_grid']
    for ax, axle in zip(axes, ('front', 'rear')):
        fit = results['tyres'][axle]
        alpha, y = arrays[f'{axle}_alpha'], arrays[f'{axle}_lateral']
        segment = arrays[f'{axle}_segment']
        names = list(dict.fromkeys(segment.tolist()))
        colours = plt.get_cmap('tab20')
        for i, name in enumerate(names):
            k = segment == name
            ax.plot(alpha[k], y[k], '.', ms=2.0, alpha=0.35, color=colours(i % 20),
                    label=name or '(between)')
        span = np.linspace(-1.0, 1.0, 401) * max(0.1, min(1.0, 1.15 * float(
            np.max(np.abs(alpha))) if len(alpha) else 0.5))
        shown = grid <= span[-1]
        ax.fill_between(grid[shown], arrays[f'{axle}_band_low'][shown],
                        arrays[f'{axle}_band_high'][shown], color=BLUE, alpha=0.25, lw=0,
                        label='95 % band')
        low, high = arrays[f'{axle}_band_negative']
        ax.fill_between(-grid[shown], low[shown], high[shown], color=BLUE, alpha=0.25, lw=0)
        ax.plot(span, tyres.curve(fit['values'], span), color=BLUE, lw=2.0, label='fit')
        ax.plot(span, tyres.curve(fit['prior'], span), '--', color=GREY, lw=1.4,
                label='prior')
        if _truth(results, axle):
            ax.plot(span, tyres.curve(_truth(results, axle), span), ':', color='black',
                    lw=1.8, label='truth (sim)')
        for edge in (-fit['alpha_range'], fit['alpha_range']):
            ax.axvline(edge, color=GREY, lw=0.8, alpha=0.6)
        v = fit['values']
        ax.set_title(f'{axle} axle   B {v["B"]:.2f}  C {v["C"]:.2f}  D {v["D"]:.3f}  '
                     f'E {v["E"]:.2f}', fontsize=10)
        ax.text(0.02, 0.98, _fixed(fit) + f'\n99 % of |slip| < {fit["alpha_range"]:.2f} rad',
                transform=ax.transAxes, va='top', fontsize=8,
                bbox={'facecolor': 'white', 'alpha': 0.85, 'edgecolor': GREY})
        ax.set_xlabel('slip angle [rad]')
        ax.set_ylim(-1.5, 1.5)
        ax.grid(alpha=0.3)
    axes[0].set_ylabel('Fy / Fz (combined slip removed)')
    axes[1].legend(loc='lower right', fontsize=7, ncol=2, markerscale=3)
    fig.tight_layout()
    return fig


def figure_residuals(plt, results, arrays):
    fig, axes = plt.subplots(2, 2, figsize=(13, 7), sharex='col')
    for column, axle in enumerate(('front', 'rear')):
        fit = results['tyres'][axle]
        alpha, y = arrays[f'{axle}_alpha'], arrays[f'{axle}_lateral']
        residual = y - tyres.curve(fit['values'], alpha)
        top, bottom = axes[0, column], axes[1, column]
        top.plot(alpha, residual, '.', ms=1.6, alpha=0.3, color=BLUE)
        edges = np.linspace(-max(0.05, np.abs(alpha).max()), max(0.05, np.abs(alpha).max()),
                            31)
        which = np.digitize(alpha, edges)
        centres, medians = [], []
        for i in range(1, len(edges)):
            if (which == i).sum() >= 10:
                centres.append(0.5 * (edges[i - 1] + edges[i]))
                medians.append(np.median(residual[which == i]))
        top.plot(centres, medians, 'o-', color=ORANGE, ms=3, label='median per bin')
        top.axhline(0.0, color='black', lw=0.8)
        top.set_ylim(-0.4, 0.4)
        top.set_title(f'{axle}: residual (data - fit), rmse {fit["rmse"]:.3f}', fontsize=10)
        top.legend(fontsize=8)
        bottom.hist(alpha, bins=edges, color=GREY)
        bottom.set_yscale('log')
        if fit['peak_alpha'] is not None:
            for edge in (-fit['peak_alpha'], fit['peak_alpha']):
                for ax in (top, bottom):
                    ax.axvline(edge, color=GREEN, lw=1.0, ls='--')
        bottom.set_title('samples per slip angle (green: fitted peak)', fontsize=10)
        bottom.set_xlabel('slip angle [rad]')
        for ax in (top, bottom):
            ax.grid(alpha=0.3)
    fig.tight_layout()
    return fig


def _empty(plt, title, reason):
    fig, ax = plt.subplots(figsize=(13, 3))
    ax.text(0.5, 0.5, reason, ha='center', va='center', fontsize=12)
    ax.set_title(title)
    ax.axis('off')
    return fig


def figure_servo(plt, results, arrays):
    if 'servo_t' not in arrays:
        return _empty(plt, 'servo', 'no steering-step segments in this recording')
    fig, axes = plt.subplots(2, 1, figsize=(13, 7))
    t = arrays['servo_t']
    values = results['servo']['values']
    title = (f'servo: delay {1000 * values["delay"]:.1f} ms, tau {1000 * values["tau"]:.1f} ms,'
             f' rate {values["rate"]:.2f} rad/s, angle = {values["gain"]:.3f} cmd '
             f'{values["offset"]:+.4f}')
    jump = int(np.argmax(np.abs(np.diff(arrays['servo_command']))))
    zoom = (t[jump] - 0.3, t[jump] + 1.3)
    for ax, limits in zip(axes, ((t[0], t[-1]), zoom)):
        k = (t >= limits[0]) & (t <= limits[1])

        def line(key, style, **kw):
            if key in arrays:
                y = np.where(np.diff(t, prepend=t[0]) > 1.0, np.nan, arrays[key])
                ax.plot(t[k], y[k], style, **kw)
        line('servo_kinematic', '-', color=ORANGE, lw=0.9, alpha=0.8,
             label='atan(L r / v) from the measurements')
        line('servo_command', '--', color=GREY, lw=1.2, label='command')
        line('servo_model', '-', color=BLUE, lw=1.6, label='identified servo model')
        line('servo_truth', ':', color='black', lw=1.6, label='true wheel angle (sim)')
        ax.set_ylabel('road-wheel angle [rad]')
        ax.grid(alpha=0.3)
    axes[0].set_title(title, fontsize=10)
    axes[0].legend(fontsize=8, ncol=4)
    axes[1].set_title('zoom on the largest step', fontsize=10)
    axes[1].set_xlabel('time within the steering segments [s] (segments 100 s apart)')
    fig.tight_layout()
    return fig


def figure_speed(plt, results, arrays):
    if 'speed_t' not in arrays:
        return _empty(plt, 'speed loop', 'no speed-step segments in this recording (or the '
                      'actuators came from an earlier fit)')
    fig, ax = plt.subplots(figsize=(13, 4.6))
    t = arrays['speed_t']
    for key, style, kw in (
            ('speed_command', '--', {'color': GREY, 'label': 'target'}),
            ('speed_vx', '-', {'color': GREEN, 'lw': 1.0, 'label': 'ground speed (smoother)'}),
            ('speed_wheel', '-', {'color': ORANGE, 'lw': 1.0, 'label': 'wheel speed (ERPM)'}),
            ('speed_model', '-', {'color': BLUE, 'lw': 1.6, 'label': 'identified model'})):
        ax.plot(t, arrays[key], style, **kw)
    v = results['speed']['values']
    ax.set_title(f'speed loop: tau accel {v["tau_accel"]:.3f} s, decel {v["tau_decel"]:.3f} s,'
                 f' limits +{v["accel_limit"]:.2f} / -{v["decel_limit"]:.2f} m/s^2',
                 fontsize=10)
    ax.set_xlabel('time within the speed-step segments [s]')
    ax.set_ylabel('speed [m/s]')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    return fig


def summary_rows(results):
    truth = results.get('truth') or {}

    def number(x):
        return '-' if x is None else f'{x:.4g}'

    rows = []

    def add(label, fit, key, true_value):
        prior, value = fit['prior'][key], fit['values'][key]
        interval = fit['ci'].get(key)
        identified = fit['identified'].get(key, False)
        change = '-' if not identified or abs(prior) < 1e-9 else \
            f'{100 * (value / prior - 1):+.1f}'
        rows.append((label, number(prior), number(value),
                     '-' if not identified or not interval else
                     f'[{interval[0]:.4g}, {interval[1]:.4g}]',
                     number(true_value), change, '' if identified else 'fixed at prior'))

    for group, label in (('servo', 'servo'), ('speed', 'speed'),
                         ('resistance', 'resistance'), ('kx', 'tyre')):
        true_group = truth.get(group)
        for key in results[group]['values']:
            true_value = true_group if group == 'kx' else (true_group or {}).get(key)
            add(f'{label}.{key}', results[group], key, true_value)
    for axle in ('front', 'rear'):
        for key in tyres.PARAMS:
            add(f'{axle}.{key}', results['tyres'][axle], key,
                truth.get('tyres', {}).get(axle, {}).get(key))
    return rows


def figure_summary(plt, results, arrays):
    rows = summary_rows(results)
    fig, ax = plt.subplots(figsize=(13, 0.26 * len(rows) + 1.2))
    ax.axis('off')
    table = ax.table(cellText=rows, loc='center', cellLoc='right', colLabels=(
        'parameter', 'prior', 'fitted', '95 % interval', 'truth (sim)', 'change %', ''),
        colWidths=(0.19, 0.10, 0.10, 0.20, 0.12, 0.10, 0.13))
    table.auto_set_font_size(False)
    table.set_fontsize(8.5)
    table.scale(1.0, 1.15)
    for (r, c), cell in table.get_celld().items():
        cell.set_edgecolor('#c9ced6')
        if r == 0:
            cell.set_facecolor('#e8ecf2')
        elif rows[r - 1][6]:
            cell.set_facecolor('#f6efe2')
    ax.set_title('fit summary (tinted rows are not identifiable from this data)', fontsize=11)
    fig.tight_layout()
    return fig


def render(folder, show=False, out=None, environment=None):
    show, warning = window_request(show, os.environ if environment is None else environment)
    if warning:
        print(f'WARNING: {warning}', flush=True)
    results, arrays = analysis.load(folder)
    out = out or os.path.join(folder, 'figures')
    os.makedirs(out, exist_ok=True)
    try:
        plt = _pyplot(show)
    except (ImportError, RuntimeError) as error:
        print(f'WARNING: no window ({error}): saving PNGs only', flush=True)
        show = False
        plt = _pyplot(False)
    makers = (figure_tyres, figure_residuals, figure_servo, figure_speed, figure_summary)
    written = []
    figures = []
    for name, make in zip(FIGURES, makers):
        figure = make(plt, results, arrays)
        path = os.path.join(out, f'{name}.png')
        figure.savefig(path, dpi=130)
        written.append(path)
        figures.append(figure)
    if show:
        try:
            plt.show()
        except Exception as error:                      # never fail the fit for a window
            print(f'WARNING: the window could not be shown ({error})', flush=True)
    for figure in figures:
        plt.close(figure)
    return written
