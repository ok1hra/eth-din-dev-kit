#!/usr/bin/env python3
"""Builds results/report.html (English) and results/report-cs.html (Czech) from the CSV files in results/."""
import csv, json, math, pathlib, re
R = pathlib.Path(__file__).parent / "results"
URL = "https://github.com/ok1hra/eth-din-dev-kit/tree/test/rs485-test"
RAW = "https://github.com/ok1hra/eth-din-dev-kit/raw/test/rs485-test/firmware/"
CABLES = ["0.5m", "15m"]
NAME = {"0.5m": "0.5 m", "15m": "15 m"}
def load(k, c): return list(csv.DictReader(open(R / f"{k}-{c}.csv")))
def baud(b): return f"{int(b):,}".replace(",", " ")

speed, bits, series = {}, {}, {}
for c in CABLES:
    rows = load("sweep", c) + load("ceiling", c)
    for r in rows: speed.setdefault(int(r["baud"]), {}).setdefault(c, {})[r["dir"]] = r
    ok = [r for r in load("sweep", c) + load("long", c) if r["test"] == "stream" and int(r["baud"]) <= 500000]
    assert all(r["good"] == "True" for r in ok)
    bits[c] = sum(int(r["bits"]) for r in ok)
    pts = []
    for b in sorted(speed):
        d = speed[b].get(c)
        if d and b >= 460800:
            s, o = (sum(int(d[x][k]) for x in ("A>B", "B>A")) for k in ("sent", "ok"))
            pts.append([b, round(100 * o / s, 2), o, s])
    series[c] = pts

def cell(r):
    o, s = int(r["ok"]), int(r["sent"])
    cls, ic = ("good", "✓") if r["good"] == "True" else ("warn", "!") if o else ("bad", "✕")
    return f'<td class="n"><span class="{cls}">{ic}</span> {o}/{s}</td>'
trs = ""
for b in sorted(speed):
    t = f'<tr{" class=over" if b > 500000 else ""}><th scope="row">{baud(b)}</th>'
    for c in CABLES:
        d = speed[b].get(c)
        if not d: t += '<td colspan="4" class="na">not measured</td>'; continue
        t += cell(d["A>B"]) + cell(d["B>A"]) + cell(d["A>B>A"])
        rtt = int(d["A>B>A"]["rtt"] or 0)
        t += f'<td class="n">{rtt / 1000:.1f}</td>' if rtt else '<td class="n">–</td>'
    trs += t + "</tr>\n"

mt = ""
mar = {c: {(int(r["pct"]), r["dir"]): r for r in load("margin", c)} for c in CABLES}
for p in range(-5, 6):
    mt += f'<tr><th scope="row">{p:+d} %</th>' + "".join(cell(mar[c][p, d]) for c in CABLES for d in ("A>B", "B>A")) + "</tr>\n"
pt = ""
pat = {c: {(int(r["baud"]), r["test"], r["dir"]): r for r in load("patterns", c)} for c in CABLES}
for b in (115200, 500000):
    for n in ("PRBS", "55", "00", "FF"):
        pt += f'<tr><th scope="row">{baud(b)}, {"pseudo-random" if n == "PRBS" else "0x" + n}</th>' + "".join(cell(pat[c][b, n, d]) for c in CABLES for d in ("A>B", "B>A")) + "</tr>\n"

page = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RS-485 measurement, ETH32POE DIN module WIFI</title>
<style>
:root{color-scheme:light;--bg:#fff;--ink:#191919;--ink2:#666;--line:#e3e3e3;--s1:#257de0;--s2:#f47230;--good:#006c10;--warn:#8a5a00;--bad:#b32425}
@media(prefers-color-scheme:dark){:root{color-scheme:dark;--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--line:#383838;--s1:#338ced;--s2:#e76624;--good:#0aac23;--warn:#fbb315;--bad:#eb6263}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 system-ui,sans-serif}
main{max-width:960px;margin:auto;padding:32px 20px 64px}h1{font-size:28px;line-height:1.2;margin:0 0 4px}h2{font-size:20px;margin:40px 0 8px}
p,ul{max-width:70ch}a{color:var(--s1)}.sub,.na,figcaption{color:var(--ink2)}.lead{font-size:18px}
.scroll{overflow-x:auto}table{border-collapse:collapse;font-size:14px;width:100%}th,td{padding:5px 10px;border-bottom:1px solid var(--line);text-align:right;white-space:nowrap;font-variant-numeric:tabular-nums}
thead th{color:var(--ink2);font-weight:500}thead .g{text-align:center;color:var(--ink)}tbody th{font-weight:500}.na{text-align:center}
.good{color:var(--good)}.warn{color:var(--warn)}.bad{color:var(--bad)}.good,.warn,.bad{font-weight:700}
.kv{width:auto}.kv th,.kv td{text-align:left;white-space:normal}figure{margin:16px 0;position:relative}svg{width:100%;height:auto;display:block}
.leg{display:flex;gap:20px;font-size:14px}.leg i{display:inline-block;width:16px;height:3px;vertical-align:middle;margin-right:6px}
#tip{position:absolute;pointer-events:none;background:var(--bg);border:1px solid var(--line);padding:6px 10px;font-size:13px;display:none;white-space:nowrap}
</style></head><body><main>
<p class="sub"><a href="report-cs.html">Česky</a></p>
<h1>RS-485 measurement</h1>
<p class="sub">ETH32POE DIN module, WIFI version with isolated transceiver ADM2587E. Two modules, 30 December 2026.</p>
<p class="lead"><b>The link runs without errors from 1200 Bd to 1 MBd in both directions, over 0.5 m and 15 m of cable.</b>
The transceiver is specified up to 500 kbit/s, so 1 MBd is twice its limit. The longer cable made no measurable difference.</p>
<p>Test firmware, source, PC script and raw data: <a href="@URL@">github.com/ok1hra/eth-din-dev-kit, branch <b>test</b>, folder rs485-test</a>.<br>
Download: <a href="@RAW@rs485-test-20261230b-usb-0x0.bin">image for USB flashing (address 0x0)</a>, <a href="@RAW@rs485-test-20261230b-ota.bin">image for update over ethernet</a>.</p>

<h2>Where the link stops working</h2>
<figure><div class="leg"><span><i style="background:var(--s1)"></i>0.5 m</span><span><i style="background:var(--s2)"></i>15 m</span></div>
<svg id="c" viewBox="0 0 900 330" role="img" aria-label="Frames delivered against speed. Both cables: 100 % up to 1 MBd, about 98 to 99 % at 1.2 to 1.4 MBd, 0 % from 1.6 MBd."></svg><div id="tip"></div>
<figcaption>Frames delivered without error, both directions together. All values are in the table below.</figcaption></figure>
<p>First errors appear at 1.2 MBd. From 1.6 MBd no frame gets through. For real use stay at or below 500 000 Bd.</p>

<h2>Results by speed</h2>
<p>Error-free frames / sent frames. Response is the average time from the end of the request to receiving the complete reply, in ms.
Payload is 16 bytes up to 2400 Bd, 64 bytes up to 115 200 Bd and 256 bytes above, which is why the response time does not fall steadily.
A “!” marks a run with any fault: lost frames, or stray bytes on the bus even if every frame arrived.</p>
<div class="scroll"><table><thead><tr><th></th><th class="g" colspan="4">0.5 m</th><th class="g" colspan="4">15 m</th></tr>
<tr><th>Bd</th><th>A→B</th><th>B→A</th><th>request/reply</th><th>response</th><th>A→B</th><th>B→A</th><th>request/reply</th><th>response</th></tr></thead><tbody>
@SPEED@</tbody></table></div>
<p>With the longer runs at 115 200 and 500 000 Bd included, @B1@ Mbit went over the 0.5 m cable and @B2@ Mbit over the 15 m cable at speeds up to 500 000 Bd, with no error.
That puts the bit error rate below @E@ for each cable (95 % confidence).</p>

<h2>Tolerance to baud rate mismatch</h2>
<p>Module A stayed at 115 200 Bd and module B was detuned. The link holds from −4 % to +5 %, the end of the tested range.</p>
<div class="scroll"><table><thead><tr><th></th><th class="g" colspan="2">0.5 m</th><th class="g" colspan="2">15 m</th></tr><tr><th>B detuned by</th><th>A→B</th><th>B→A</th><th>A→B</th><th>B→A</th></tr></thead><tbody>
@MARGIN@</tbody></table></div>

<h2>Data patterns</h2>
<p>Constant, alternating and pseudo-random data, 256 byte payload. No errors.</p>
<div class="scroll"><table><thead><tr><th></th><th class="g" colspan="2">0.5 m</th><th class="g" colspan="2">15 m</th></tr><tr><th>Bd, data</th><th>A→B</th><th>B→A</th><th>A→B</th><th>B→A</th></tr></thead><tbody>
@PATTERN@</tbody></table></div>

<h2>Quiet bus</h2>
<p>Measured on the 0.5 m cable. An idle bus produced no bytes on either module in 5 s. Switching on the supply of one module (one attempt) put nothing on the bus either.</p>

<h2>Setup</h2>
<table class="kv"><tbody>
<tr><th>Modules</th><td>A = din485-39bb, B = din485-39d3, test firmware 20261230 and 20261230b, supply about 13 V</td></tr>
<tr><th>Transceiver</th><td>ADM2587E, isolated, half duplex, 500 kbit/s maximum by datasheet</td></tr>
<tr><th>Wiring</th><td>J7 pin 7 = 485+, pin 8 = 485−, shield = isolated ground. 120 Ω termination on both modules, no bias resistors.</td></tr>
<tr><th>Cable</th><td>0.5 m and 15 m, UTP Cat 5e. UTP has no shield, so the cable shield did not connect the isolated grounds.</td></tr>
<tr><th>Method</th><td>8N1 frames with 16, 64 or 256 byte pseudo-random payload, sequence number and CRC-16. Control and readout over ethernet, because USB disconnects RS-485 from the processor.</td></tr>
</tbody></table>
<h2>Not covered</h2>
<p>Cables longer than 15 m, more than two modules on one bus, interference and temperature. Every module has a fixed 120 Ω termination, so a third module would overload the bus.</p>
</main><script>
const S=@SERIES@,N={"0.5m":"0.5 m","15m":"15 m"},C={"0.5m":"var(--s1)","15m":"var(--s2)"},L=52,W=830,T=24,H=250,x=b=>L+(b-4e5)/17e5*W,y=p=>T+H-p/100*H;
let g='';const t=(X,Y,s,a='middle')=>`<text x="${X}" y="${Y}" text-anchor="${a}" fill="var(--ink2)" font-size="13">${s}</text>`;
for(const p of[0,25,50,75,100])g+=`<path d="M${L} ${y(p)}H${L+W}" stroke="var(--line)"/>`+t(L-8,y(p)+4,p+' %','end');
for(const b of[5e5,1e6,15e5,2e6])g+=t(x(b),T+H+22,b/1e6+' MBd');
g+=`<path d="M${x(5e5)} ${T}V${T+H}" stroke="var(--ink2)" stroke-width="1.5" stroke-dasharray="6 4"/>`+t(x(5e5)+8,T+H-14,'transceiver limit 0.5 MBd','start');
for(const k in S)g+=`<path d="M${S[k].map(p=>x(p[0])+' '+y(p[1])).join('L')}" fill="none" stroke="${C[k]}" stroke-width="2" stroke-linejoin="round"/>`;
for(const k in S)for(const p of S[k])g+=`<circle cx="${x(p[0])}" cy="${y(p[1])}" r="${k=='15m'?4:6}" fill="${C[k]}" stroke="var(--bg)" stroke-width="${k=='15m'?1:0}"/>`;
g+=`<path id="h" stroke="var(--ink2)" d=""/>`;const c=document.getElementById('c'),tip=document.getElementById('tip');c.innerHTML=g;
const B=[...new Set(Object.values(S).flat().map(p=>p[0]))];
c.onpointermove=e=>{const r=c.getBoundingClientRect(),X=(e.clientX-r.left)*900/r.width,b=B.reduce((a,q)=>Math.abs(x(q)-X)<Math.abs(x(a)-X)?q:a);
document.getElementById('h').setAttribute('d',`M${x(b)} ${T}V${T+H}`);tip.innerHTML=`<b>${b.toLocaleString('en').replace(/,/g,' ')} Bd</b><br>`+Object.keys(S).map(k=>{const p=S[k].find(p=>p[0]==b);return N[k]+': '+(p?`${p[1]} % (${p[2]}/${p[3]})`:'not measured')}).join('<br>');
tip.style.display='block';const q=x(b)*r.width/900;tip.style.left=(q>r.width/2?q-tip.offsetWidth-10:q+10)+'px';tip.style.top=c.offsetTop+r.height*.3+'px'};
c.onpointerleave=()=>{tip.style.display='none';document.getElementById('h').setAttribute('d','')};
</script></body></html>
"""
worst = 3 / min(bits.values())
e = math.floor(math.log10(worst)); m = math.ceil(worst / 10 ** e)   # round up, it is an upper bound
for k, v in dict(URL=URL, RAW=RAW, SPEED=trs, MARGIN=mt, PATTERN=pt, SERIES=json.dumps(series), B1=f"{bits['0.5m']/1e6:.1f}", B2=f"{bits['15m']/1e6:.1f}",
                 E=f"{m}·10<sup>{int(e)}</sup>").items(): page = page.replace(f"@{k}@", v)
(R / "report.html").write_text(page)

CS = [  # (English, Czech), every English text must be present
 ('<html lang="en">', '<html lang="cs">'),
 ('<title>RS-485 measurement, ETH32POE DIN module WIFI', '<title>Měření RS-485, DIN modul ETH32POE WIFI'),
 ('<a href="report-cs.html">Česky</a>', '<a href="report.html">English</a>'),
 ('<h1>RS-485 measurement', '<h1>Měření RS-485'),
 ('ETH32POE DIN module, WIFI version with isolated transceiver ADM2587E. Two modules, 30 December 2026.', 'DIN modul ETH32POE, verze WIFI s izolovaným budičem ADM2587E. Dva moduly, 30. prosince 2026.'),
 ('The link runs without errors from 1200 Bd to 1 MBd in both directions, over 0.5 m and 15 m of cable.', 'Spojení běží bez chyb od 1200 Bd do 1 MBd v obou směrech, na kabelu 0,5 m i 15 m.'),
 ('The transceiver is specified up to 500 kbit/s, so 1 MBd is twice its limit. The longer cable made no measurable difference.', 'Budič je podle datasheetu do 500 kbit/s, 1 MBd je tedy dvojnásobek jeho limitu. Delší kabel se na výsledku měřitelně neprojevil.'),
 ('Test firmware, source, PC script and raw data:', 'Testovací firmware, zdrojový kód, skript pro PC a naměřená data:'),
 ('branch <b>test</b>, folder rs485-test', 'větev <b>test</b>, složka rs485-test'),
 ('Download:', 'Ke stažení:'), ('image for USB flashing (address 0x0)', 'obraz pro nahrání přes USB (adresa 0x0)'),
 ('image for update over ethernet', 'obraz pro aktualizaci po ethernetu'),
 ('Where the link stops working', 'Kde spojení přestává fungovat'),
 ('Frames delivered against speed. Both cables: 100 % up to 1 MBd, about 98 to 99 % at 1.2 to 1.4 MBd, 0 % from 1.6 MBd.', 'Doručené rámce podle rychlosti. Oba kabely: 100 % do 1 MBd, asi 98 až 99 % při 1,2 až 1,4 MBd, 0 % od 1,6 MBd.'),
 ('Frames delivered without error, both directions together. All values are in the table below.', 'Rámce doručené bez chyby, oba směry dohromady. Všechny hodnoty jsou v tabulce níže.'),
 ('First errors appear at 1.2 MBd. From 1.6 MBd no frame gets through. For real use stay at or below 500 000 Bd.', 'První chyby se objevují při 1,2 MBd. Od 1,6 MBd neprojde žádný rámec. V běžném provozu nepřekračujte 500 000 Bd.'),
 ('Results by speed', 'Výsledky podle rychlosti'),
 ('Error-free frames / sent frames. Response is the average time from the end of the request to receiving the complete reply, in ms.', 'Bezchybné rámce / odeslané rámce. Odezva je průměrná doba od konce dotazu do přijetí celé odpovědi, v ms.'),
 ('Payload is 16 bytes up to 2400 Bd, 64 bytes up to 115 200 Bd and 256 bytes above, which is why the response time does not fall steadily.', 'Rámec nese 16 bajtů dat do 2400 Bd, 64 bajtů do 115 200 Bd a 256 bajtů nad tím, proto odezva neklesá plynule.'),
 ('A “!” marks a run with any fault: lost frames, or stray bytes on the bus even if every frame arrived.', 'Znak „!“ označuje měření s jakoukoli závadou: ztracené rámce, nebo cizí bajty na sběrnici, i když všechny rámce došly.'),
 ('request/reply', 'dotaz/odpověď'), ('>response<', '>odezva<'), ('not measured</td>', 'neměřeno</td>'),
 ('With the longer runs at 115 200 and 500 000 Bd included,', 'Včetně delších běhů na 115 200 a 500 000 Bd prošlo'),
 ('Mbit went over the 0.5 m cable and', 'Mbit kabelem 0,5 m a'),
 ('Mbit over the 15 m cable at speeds up to 500 000 Bd, with no error.', 'Mbit kabelem 15 m při rychlostech do 500 000 Bd, bez jediné chyby.'),
 ('That puts the bit error rate below', 'Bitová chybovost je tedy pod'), ('for each cable (95 % confidence)', 'pro každý kabel (spolehlivost 95 %)'),
 ('Tolerance to baud rate mismatch', 'Odolnost proti rozladění rychlosti'),
 ('Module A stayed at 115 200 Bd and module B was detuned. The link holds from −4 % to +5 %, the end of the tested range.', 'Modul A zůstal na 115 200 Bd a modul B byl rozladěný. Spojení drží od −4 % do +5 %, což je konec zkoušeného rozsahu.'),
 ('B detuned by', 'Rozladění B'), ('Data patterns', 'Datové vzory'),
 ('Constant, alternating and pseudo-random data, 256 byte payload. No errors.', 'Konstantní, střídavá a pseudonáhodná data, 256 bajtů v rámci. Bez chyb.'),
 ('>Bd, data<', '>Bd, data<'), ('pseudo-random</th>', 'pseudonáhodná</th>'),
 ('Quiet bus', 'Klid na sběrnici'),
 ('Measured on the 0.5 m cable. An idle bus produced no bytes on either module in 5 s. Switching on the supply of one module (one attempt) put nothing on the bus either.', 'Měřeno na kabelu 0,5 m. Na sběrnici v klidu nepřijal za 5 s žádný z modulů ani bajt. Ani zapnutí napájení jednoho modulu (jeden pokus) na sběrnici nic nevyslalo.'),
 ('<h2>Setup', '<h2>Uspořádání měření'), ('>Modules<', '>Moduly<'), ('test firmware 20261230 and 20261230b, supply about 13 V', 'testovací firmware 20261230 a 20261230b, napájení asi 13 V'),
 ('>Transceiver<', '>Budič<'), ('isolated, half duplex, 500 kbit/s maximum by datasheet', 'izolovaný, poloviční duplex, podle datasheetu nejvýše 500 kbit/s'),
 ('>Wiring<', '>Zapojení<'), ('shield = isolated ground. 120 Ω termination on both modules, no bias resistors.', 'stínění = izolovaná zem. Zakončení 120 Ω na obou modulech, bez předpěťových rezistorů.'),
 ('>Cable<', '>Kabel<'), ('0.5 m and 15 m, UTP Cat 5e. UTP has no shield, so the cable shield did not connect the isolated grounds.', '0,5 m a 15 m, UTP Cat 5e. UTP nemá stínění, izolované země tedy nebyly stíněním kabelu propojené.'),
 ('>Method<', '>Postup<'), ('8N1 frames with 16, 64 or 256 byte pseudo-random payload, sequence number and CRC-16. Control and readout over ethernet, because USB disconnects RS-485 from the processor.', 'Rámce 8N1 s 16, 64 nebo 256 bajty pseudonáhodných dat, pořadovým číslem a CRC-16. Ovládání a čtení po ethernetu, protože USB odpojuje RS-485 od procesoru.'),
 ('Not covered', 'Co měření nepokrývá'),
 ('Cables longer than 15 m, more than two modules on one bus, interference and temperature. Every module has a fixed 120 Ω termination, so a third module would overload the bus.', 'Kabely delší než 15 m, více než dva moduly na sběrnici, rušení a teplotu. Každý modul má pevné zakončení 120 Ω, třetí modul by tedy sběrnici přetěžoval.'),
 ('transceiver limit 0.5 MBd', 'limit budiče 0,5 MBd'), ("'not measured'", "'neměřeno'"),
 ("b/1e6+' MBd'", "String(b/1e6).replace('.',',')+' MBd'"), ("${p[1]} %", "${String(p[1]).replace('.',',')} %"),
 ('"0.5m":"0.5 m"', '"0.5m":"0,5 m"'), ('</i>0.5 m<', '</i>0,5 m<'), ('>0.5 m</th>', '>0,5 m</th>'),
]
cs = re.sub(r"(?<!\n)\n(?=[A-Z][a-z]|The |A “)", " ", page)      # join wrapped sentences
for a, b in CS:
    assert a in cs, a
    cs = cs.replace(a, b)
cs = re.sub(r'(<td class="n">\d+)\.(\d</td>)', r"\1,\2", cs)       # decimal comma
cs = re.sub(r"(\d)\.(\d) Mbit", r"\1,\2 Mbit", cs)
(R / "report-cs.html").write_text(cs)
print({c: bits[c] for c in CABLES}, worst, series)
