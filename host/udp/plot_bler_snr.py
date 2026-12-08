"""Plot measured pilot SNR against hardware BLER from benchmark_bler_grid phases.csv."""
import argparse
import csv
from collections import defaultdict
import math
from pathlib import Path
from statistics import mean, stdev


def summarize(path, width):
    bins = defaultdict(list)
    missing = 0
    with path.open(newline='') as fp:
        for row in csv.DictReader(fp):
            if not row['mean_snr_db']:
                missing += 1
                continue
            snr = float(row['mean_snr_db'])
            key = (row['modulation'], row['receiver_mode'], math.floor(snr / width))
            bins[key].append((snr, int(row['bad_blocks']), int(row['observed_blocks'])))
    rows = []
    for (mod, mode, index), phases in sorted(bins.items()):
        bad = sum(p[1] for p in phases)
        blocks = sum(p[2] for p in phases)
        phase_bler = [errors / count for _, errors, count in phases]
        rows.append(dict(modulation=mod, receiver_mode=mode, snr_bin_low_db=index*width,
                         snr_bin_high_db=(index+1)*width, phases=len(phases),
                         mean_snr_db=mean(p[0] for p in phases), bad_blocks=bad,
                         observed_blocks=blocks, pooled_bler=bad / blocks,
                         mean_phase_bler=mean(phase_bler),
                         sd_phase_bler=stdev(phase_bler) if len(phases) > 1 else ''))
    if not rows:
        raise ValueError('No phases with measured SNR')
    return rows, missing


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phases', type=Path)
    parser.add_argument('--out', required=True, type=Path, help='output stem for CSV, SVG and PDF')
    parser.add_argument('--bin-db', type=float, default=0.5)
    args = parser.parse_args()
    if not math.isfinite(args.bin_db) or args.bin_db <= 0:
        parser.error('--bin-db must be finite and positive')
    rows, missing = summarize(args.phases, args.bin_db)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.with_suffix('.csv').open('w', newline='') as fp:
        writer = csv.DictWriter(fp, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    plt.rcParams.update({'font.size':8, 'pdf.fonttype':42, 'svg.hashsalt':'pilot-snr',
                         'axes.spines.right':False, 'axes.spines.top':False})
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.7), sharey=True)
    styles = [('both_off','Both off','#333333','o'), ('decoder_only','Decoder only','#336996','s'),
              ('plane_only','Plane only','#b8651a','^'), ('both_on','Both on','#267555','D')]
    for ax, mod in zip(axes, ('QPSK','16-QAM','64-QAM')):
        for mode, _, color, marker in styles:
            mode_rows = [r for r in rows if r['modulation']==mod and r['receiver_mode']==mode]
            # Break lines at empty bins and zero-error points on the logarithmic scale.
            xs, ys = [], []
            previous = None
            for r in mode_rows:
                if previous is not None and not math.isclose(previous, r['snr_bin_low_db'], abs_tol=1e-8):
                    xs.append(float('nan'))
                    ys.append(float('nan'))
                xs.append(r['mean_snr_db'])
                ys.append(r['pooled_bler'] or float('nan'))
                previous = r['snr_bin_high_db']
                if not r['bad_blocks']:
                    ax.plot(xs[-1], 1/r['observed_blocks'], marker='v', ms=4, mec=color, mfc='white')
            ax.plot(xs, ys, color=color, marker=marker, ms=3.2, lw=.95)
        ax.set_xlabel(f'{mod}\nPilot SNR (dB)')
        ax.set_yscale('log')
        ax.grid(axis='y', which='major', lw=.45, color='.85')
    axes[0].set_ylabel('Block error rate')
    legend = [Line2D([],[],color=c,marker=m,ms=4,lw=1,label=l) for _,l,c,m in styles]
    fig.legend(handles=legend,loc='upper center',ncol=4,frameon=False)
    fig.subplots_adjust(left=.095,right=.99,wspace=.16,bottom=.23,top=.81)
    for ext in ['pdf','svg']:
        metadata = {'Date': None} if ext == 'svg' else {'CreationDate': None}
        fig.savefig(args.out.with_suffix('.' + ext), bbox_inches='tight', pad_inches=.04, metadata=metadata)
    svg = args.out.with_suffix('.svg')
    svg.write_text('\n'.join(line.rstrip() for line in svg.read_text().splitlines()) + '\n')
    print(f'{len(rows)} occupied bins; {missing} phases without a valid SNR estimate')


if __name__ == '__main__':
    main()
