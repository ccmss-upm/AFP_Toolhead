"""Barrido ADD simétrico. Python 3; numpy, numba, matplotlib, reportlab.
Ejecutar: python barrido_ADD.py [--test] [--out resultados_ADD]
"""
import argparse, csv, io, itertools, math
from pathlib import Path
import numpy as np
from numba import njit
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, PageBreak, Table, TableStyle
from reportlab.lib.styles import getSampleStyleSheet
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4

SHORES=[65,70,75,80,85,90,95]
THICK=[1,2,3,4,5,6]
WIDTHS=[3.175,6.35,12.7,25.4]
LOADS=[5,10,20,40,60,80,100,150,200]
MUS=[.2,.4,.6,.8]
W=30.; HT=.18; CORE=32.; C=12.; FS=2.
NX,NY=121,161
# Ventanas exploratorias, no límites certificados.
PMEAN=3.; PMAX=6.; STRAIN=.15; ASPECT=3.

def young(s): return .0981*(56+7.62336*s)/(.137505*(254-2.54*s))

@njit(cache=True)
def projected_sor(b,dx,dy):
    ny,nx=b.shape; p=np.zeros((ny+2,nx+2)); ax=1/dx**2; ay=1/dy**2
    diag=2*(ax+ay); omega=1.85
    for it in range(6000):
        change=0.; scale=1e-12
        for j in range(1,ny+1):
            for i in range(1,nx+1):
                old=p[j,i]; v=max(0.,old+omega*((ax*(p[j,i-1]+p[j,i+1])+ay*(p[j-1,i]+p[j+1,i])+b[j-1,i-1])/diag-old))
                p[j,i]=v; change=max(change,abs(v-old)); scale=max(scale,v)
        if change<1e-7*scale and it>20: return p,True
    return p,False

def contact(s,t,w,F):
    # Dos capas iguales: desplazamientos sumados; radio reducido R/2.
    R=(CORE/2+t)/2; G=young(s)/3; k=C*G/(2*t**3)
    y=np.linspace(-W/2,W/2,NY); dy=y[1]-y[0]
    mask=np.abs(y)<=w/2
    # Fracción de cada celda transversal ocupada por tow (integración).
    weights=np.maximum(0,np.minimum(y+dy/2,w/2)-np.maximum(y-dy/2,-w/2))/dy
    def solve(d):
        L=max(.6,1.3*np.sqrt(6*R*d)); x=np.linspace(-L,L,NX); dx=x[1]-x[0]
        h=d-x[None,:]**2/(2*R)-HT*(~mask[:,None])
        b=k*h[1:-1,1:-1]
        p,converged=projected_sor(b,dx,dy)
        return p,x,dx,p.sum()*dx*dy,converged
    lo=0.; hi=.1
    for _ in range(30):
        if solve(hi)[3]>=F: break
        hi*=2
    for _ in range(23):
        d=(lo+hi)/2; p,x,dx,total,ok=solve(d)
        if abs(total-F)/F<.001: break
        if total<F: lo=d
        else: hi=d
    ft=(p*weights[:,None]).sum()*dx*dy
    active=p>max(p.max()*1e-5,1e-10)
    area=(active*weights[:,None]).sum()*dx*dy
    peak=p[weights>0].max()*10; mean=10*ft/max(area,1e-15)
    a=np.max(np.abs(x[active[NY//2]])) if active[NY//2].any() else 0
    valid=ok and abs(total-F)/F<.002 and d/(2*t)<=STRAIN and a/t>=ASPECT
    r=dict(shore=s,t=t,D=CORE+2*t,w=w,F=F,E=young(s),delta=d,strain=d/(2*t),aspect=a/t,mean=mean,peak=peak,eta=ft/total,ft=ft,area=area,force_error=abs(total-F)/F,converged=ok,valid=valid)
    r['eligible']=valid and mean<=PMEAN and peak<=PMAX
    for mu in MUS: r[f'traction_{mu}']=2*mu*ft
    return r,p,x,y

def figure(r,p,x,y):
    fig,ax=plt.subplots(1,2,figsize=(10,3.15),layout='constrained')
    im=ax[0].pcolormesh(x,y,p*10,shading='auto',cmap='viridis',vmin=0,vmax=max(PMAX,r['peak'],p.max()*10)); fig.colorbar(im,ax=ax[0],label='bar')
    for edge in [-r['w']/2,r['w']/2]: ax[0].axhline(edge,color='white',ls='--',lw=.8)
    ax[0].set(xlabel='Avance x [mm]',ylabel='Ancho y [mm]',title='Presión en una cara del tow')
    ax[1].plot(y,p[:,len(x)//2]*10); ax[1].axhline(PMAX,ls='--',color='gray'); ax[1].set(xlabel='y [mm]',ylabel='bar',title='Perfil transversal, x=0'); ax[1].grid(alpha=.25)
    return fig

def image(fig):
    b=io.BytesIO(); fig.savefig(b,format='png',dpi=115); plt.close(fig); b.seek(0); return Image(b,width=500,height=157)

def table(data,widths=None):
    q=Table(data,colWidths=widths,repeatRows=1); q.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor('#24465a')),('TEXTCOLOR',(0,0),(-1,0),colors.white),('FONTNAME',(0,0),(-1,0),'Helvetica-Bold'),('FONTSIZE',(0,0),(-1,-1),8),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.white,colors.HexColor('#edf2f5')]),('BOTTOMPADDING',(0,0),(-1,-1),6)])); return q

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--test',action='store_true'); ap.add_argument('--out',default='resultados_ADD'); args=ap.parse_args(); out=Path(args.out); out.mkdir(parents=True,exist_ok=True)
    cases=list(itertools.product([70] if args.test else SHORES,[1,3] if args.test else THICK,[6.35] if args.test else WIDTHS,[20,60] if args.test else LOADS))
    styles=getSampleStyleSheet(); story=[]; rows=[]
    def text(s,style='BodyText'): story.append(Paragraph(s,styles[style]))
    text('AFP | Selección de rodillos ADD','Title'); text(f'{len(cases)} simulaciones de contacto · '+('MODO PRUEBA' if args.test else 'Barrido completo'),'Heading2')
    text('Dos rodillos iguales, ambos motorizados. Núcleo 32 mm, ancho 30 mm, tow centrado de 0,18 mm. Modelo lineal de capa delgada incompresible, c=12, radio equivalente R/2 y flexibilidad doble. E estimado por Gent, no por el módulo al 100% de la ficha HF. Fuerza de cierre por interfaz, no suma de actuadores.')
    text('Tracción ideal = 2 μ F_tow; resistencia admisible = tracción/2. No incluye límite de par, adhesión, velocidad, temperatura ni compresibilidad del tow. μ es una hipótesis. Ventanas exploratorias: media ≤3 bar, pico ≤6 bar, indentación por capa/t ≤0,15, a/t ≥3. Si no se cumplen, no se certifica el diseño. La presión fuera del tow no contribuye a la tracción.')
    text('Fuente de materiales: INAPRENE Tipo HF, ficha INELAS. Malla 121 × 161; convergencia SOR proyectado y equilibrio de fuerza comprobados. El modelo no sustituye FEM ni ensayo físico.'); story.append(PageBreak())
    for i,(s,t,w,F) in enumerate(cases,1):
        r,p,x,y=contact(s,t,w,F); rows.append(r); print(f'{i}/{len(cases)} HF-{s} t={t} w={w} F={F}',flush=True)
        text(f'Prueba {i:04d} | HF-{s}A · goma {t} mm','Heading2'); text(f'Ø exterior {r["D"]:.0f} mm · tow {w:g} mm · cierre {F:g} N · E estimado {r["E"]:.2f} MPa')
        story.append(image(figure(r,p,x,y)))
        text(f'Media {r["mean"]:.2f} bar | Pico {r["peak"]:.2f} bar | Carga útil {100*r["eta"]:.1f}% | δ/t {r["strain"]:.3f} | a/t {r["aspect"]:.2f} | Error fuerza {100*r["force_error"]:.3f}%')
        text('Estado: '+('Dentro de ventanas' if r['eligible'] else 'Fuera de ventanas o validez')+f' | Convergencia: {r["converged"]}')
        story.append(table([['μ']+[str(m) for m in MUS],['Tracción ideal [N]']+[f'{r[f"traction_{m}"]:.2f}' for m in MUS],['Resistencia admisible [N]']+[f'{r[f"traction_{m}"]/FS:.2f}' for m in MUS]],[160,85,85,85,85])); story.append(PageBreak())
    with (out/'detalle.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),delimiter=';'); writer.writeheader(); writer.writerows(rows)
    # Ranking: cobertura y peor resistencia admisible normalizada por ancho, μ=0.4.
    ranking=[]; widths=sorted({r['w'] for r in rows})
    for s,t in sorted({(r['shore'],r['t']) for r in rows}):
        group=[r for r in rows if (r['shore'],r['t'])==(s,t)]
        best=[max([r['traction_0.4']/FS/w for r in group if r['w']==w and r['eligible']],default=0) for w in widths]
        ranking.append(dict(shore=s,t=t,D=CORE+2*t,coverage=sum(v>0 for v in best),worst=min(best),average=float(np.mean(best))))
    ranking.sort(key=lambda r:(r['coverage'],r['worst'],r['average']),reverse=True)
    with (out/'ranking.csv').open('w',newline='',encoding='utf-8-sig') as f:
        wr=csv.DictWriter(f,fieldnames=list(ranking[0]),delimiter=';'); wr.writeheader(); wr.writerows(ranking)
    text('Comparativa final','Title'); text('Ranking por cobertura de anchos, después peor y media de resistencia admisible por mm de tow (μ=0,4; FS=2). Solo cuentan condiciones dentro de las ventanas y con validez numérica. No se fuerza una selección si no hay candidatos suficientes.')
    data=[['HF','Goma mm','Ø mm','Cobertura','Peor N/mm','Media N/mm']]+[[r['shore'],r['t'],r['D'],f"{r['coverage']}/{len(widths)}",f"{r['worst']:.3f}",f"{r['average']:.3f}"] for r in ranking]; story.append(table(data))
    chosen=[r for r in ranking if r['coverage']==len(widths)][:3]; text('Candidatos para validar','Heading2'); text(', '.join(f"HF-{r['shore']}A / {r['t']} mm" for r in chosen) or 'Ninguno cumple todas las ventanas para todos los anchos. Revisar hipótesis y modelo antes de fabricar.')
    for w in widths:
        story.append(PageBreak()); text(f'Comparativa de tracción | tow {w:g} mm','Heading2'); fig,ax=plt.subplots(1,2,figsize=(10,3.15),layout='constrained')
        for c in (chosen or ranking[:3]):
            g=sorted([r for r in rows if r['w']==w and r['shore']==c['shore'] and r['t']==c['t']],key=lambda r:r['F']); label=f"HF-{c['shore']} / {c['t']} mm"
            ax[0].plot([r['F'] for r in g],[r['traction_0.4']/FS for r in g],'.-',label=label); ax[1].plot([r['F'] for r in g],[r['peak'] for r in g],'.-',label=label)
            good=[r for r in g if r['eligible']]; ax[0].scatter([r['F'] for r in good],[r['traction_0.4']/FS for r in good],marker='o',facecolors='none',edgecolors='black',s=75)
        ax[0].set(xlabel='Cierre [N]',ylabel='Resistencia admisible [N]'); ax[1].set(xlabel='Cierre [N]',ylabel='Pico [bar]'); ax[1].axhline(PMAX,ls='--',color='gray'); ax[0].legend(fontsize=7); ax[1].legend(fontsize=7); story.append(image(fig)); text('Círculos abiertos: condiciones dentro de ventanas. Las demás curvas son orientativas. Si no hay candidatos completos se muestran los primeros del ranking, no recomendaciones de fabricación.')
    def footer(c,d): c.setFont('Helvetica',8); c.drawString(48,25,'AFP / ADD · Simulación exploratoria'); c.drawRightString(547,25,str(d.page))
    SimpleDocTemplate(str(out/'informe_ADD.pdf'),pagesize=A4,leftMargin=47,rightMargin=47,topMargin=40,bottomMargin=40).build(story,onFirstPage=footer,onLaterPages=footer)
if __name__=='__main__': main()
