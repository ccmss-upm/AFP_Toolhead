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
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4

SHORES=[65,70,75,80,85]
THICK=[2,4,6]
WIDTHS=[3.175,6.35,12.7,25.4]
LOADS=[5,10,20,40,60,80,100,150,200]
MUS=[.4]
W=30.; HT=.18; CORE=32.; C=12.; FS=2.
NX,NY=61,81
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


# Objetivo común, editable. Fuerza de cierre máxima exploratoria.
PULL=10.; MU=.4; MAX_CLOSE=200.

def target(s,t,w):
    # Ajustar directamente la indentación para obtener la carga útil requerida.
    # Se conserva el modelo de contacto anterior, evitando una doble bisección.
    R=(CORE/2+t)/2; k=C*young(s)/3/(2*t**3)
    y=np.linspace(-W/2,W/2,NY); dy=y[1]-y[0]
    weights=np.maximum(0,np.minimum(y+dy/2,w/2)-np.maximum(y-dy/2,-w/2))/dy
    mask=np.abs(y)<=w/2
    def solve(d):
        L=max(.6,1.3*np.sqrt(6*R*d)); x=np.linspace(-L,L,NX); dx=x[1]-x[0]
        h=d-x[None,:]**2/(2*R)-HT*(~mask[:,None]); p,ok=projected_sor(k*h[1:-1,1:-1],dx,dy)
        ft=(p*weights[:,None]).sum()*dx*dy; F=p.sum()*dx*dy
        return p,x,dx,ft,F,ok
    goal=FS*PULL/(2*MU); lo=0.; hi=.1
    for _ in range(25):
        if solve(hi)[3]>=goal: break
        hi*=2
    for _ in range(25):
        d=(lo+hi)/2; p,x,dx,ft,F,ok=solve(d)
        if abs(ft-goal)/goal<.001: break
        if ft<goal: lo=d
        else: hi=d
    active=p>max(p.max()*1e-5,1e-10); area=(active*weights[:,None]).sum()*dx*dy
    a=np.max(np.abs(x[active[NY//2]])) if active[NY//2].any() else 0
    mean=10*ft/max(area,1e-15); peak=p[weights>0].max()*10
    r=dict(shore=s,t=t,D=CORE+2*t,w=w,F=F,mean=mean,peak=peak,eta=ft/F,strain=d/(2*t),aspect=a/t,traction=2*MU*ft,error=abs(ft-goal)/goal,converged=ok)
    r['valid']=bool(ok and r['error']<=.002 and r['strain']<=STRAIN and r['aspect']>=ASPECT)
    r['pass']=bool(r['valid'] and F<=MAX_CLOSE and mean<=PMEAN and peak<=PMAX)
    r['risk']=max(mean/PMEAN,peak/PMAX,r['strain']/STRAIN,ASPECT/max(r['aspect'],1e-9),F/MAX_CLOSE, r['error']/.002, 0 if ok else 100)
    return r,p,x,y

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--test',action='store_true'); ap.add_argument('--out',default=str(Path(__file__).resolve().parent/'resultados_ADD_15')); args=ap.parse_args(); out=Path(args.out); out.mkdir(parents=True,exist_ok=True)
    groups=[]; rows=[]
    for i,(s,t) in enumerate(itertools.product(SHORES,THICK),1):
        if args.test and i>1: break
        g=[]
        for w in WIDTHS:
            r,p,x,y=target(s,t,w); r['id']=f'R{i:02d}'; rows.append(r); g.append((r,p,x,y)); print(r['id'],w,flush=True)
        groups.append(g)
    ranking=sorted(groups,key=lambda g:(-sum(v[0]['pass'] for v in g),max(v[0]['risk'] for v in g),max(v[0]['F'] for v in g)))
    def save(name,data):
        with (out/name).open('w',newline='',encoding='utf-8-sig') as f:
            wr=csv.DictWriter(f,fieldnames=list(data[0]),delimiter=';'); wr.writeheader(); wr.writerows(data)
    save('detalle.csv',rows); save('ranking.csv',[dict(rank=i,id=g[0][0]['id'],shore=g[0][0]['shore'],t=g[0][0]['t'],cumple=sum(v[0]['pass'] for v in g),risk=max(v[0]['risk'] for v in g),cierre_max=max(v[0]['F'] for v in g)) for i,g in enumerate(ranking,1)])
    navy='#17354B'; teal='#087E83'; gray='#526778'; styles=getSampleStyleSheet(); story=[]
    styles.add(ParagraphStyle(name='Kicker',fontName='Helvetica-Bold',fontSize=10,textColor=colors.HexColor(teal),spaceAfter=12))
    styles.add(ParagraphStyle(name='Big',fontName='Helvetica-Bold',fontSize=25,leading=29,textColor=colors.HexColor(navy),spaceAfter=14))
    styles['BodyText'].fontSize=10; styles['BodyText'].leading=15; styles['BodyText'].spaceAfter=9
    def txt(s,style='BodyText'): story.append(Paragraph(s,styles[style]))
    def heading(k,s): txt(k,'Kicker'); txt(s,'Big')
    def tab(data,widths):
        q=Table(data,colWidths=widths,repeatRows=1); q.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor(navy)),('TEXTCOLOR',(0,0),(-1,0),colors.white),('FONTNAME',(0,0),(-1,0),'Helvetica-Bold'),('FONTSIZE',(0,0),(-1,-1),9),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.HexColor('#EDF4F5'),colors.white]),('TOPPADDING',(0,0),(-1,-1),8),('BOTTOMPADDING',(0,0),(-1,-1),8)])); story.append(q)
    def img(fig,w=500,h=280):
        b=io.BytesIO(); fig.savefig(b,format='png',dpi=145); plt.close(fig); b.seek(0); story.append(Image(b,width=w,height=h))
    heading('AFP / ADD   |   DECISIÓN DE DISEÑO','Selección de rodillos HF')
    txt(f'{len(groups)} rodillos · 4 anchos · {PULL:g} N de resistencia común · {FS*PULL:g} N de tracción objetivo · fricción {MU:g}')
    txt('Tres primeras opciones para ensayo','Heading2')
    for i,g in enumerate(ranking[:3],1):
        r=g[0][0]; n=sum(v[0]['pass'] for v in g); txt(f'<b>{i:02d} / {r["id"]} · HF-{r["shore"]}A · goma {r["t"]} mm · Ø{r["D"]:.0f} mm</b><br/>{n}/4 anchos cumplen; cierre máximo {max(v[0]["F"] for v in g):.1f} N. '+('Candidato dentro de ventanas.' if n==4 else 'Solo candidato exploratorio; no aprobado para fabricar.'))
    txt('Cómo leer el ranking','Heading2'); txt('Primero se prioriza el número de anchos que cumplen todos los criterios; después, la menor peor desviación normalizada respecto a los límites y finalmente el menor cierre máximo. Si ninguno cumple, los tres primeros son únicamente prioridades de ensayo, no diseños validados.')
    txt('Hipótesis y límites','Heading2'); txt('Dos rodillos iguales motorizados, núcleo 32 mm, ancho 30 mm, tow centrado de 0,18 mm. Modelo incompresible de capa delgada, radio equivalente R/2 y dos capas en serie; E estimado por Gent. Malla exploratoria 61 × 81. Tracción ideal = 2 μ F_tow; no incluye límite de par, adhesión ni velocidad. Límites provisionales: media 3 bar, pico 6 bar, deformación por capa 0,15, a/t mínimo 3, cierre máximo 200 N y error de tracción 0,2%. Validar fricción, resistencia y malla antes de fabricar.')
    story.append(PageBreak()); heading('02 / COMPARATIVA','Ranking de las configuraciones')
    tab([['Pos.','Rodillo','HF-A','Goma','Ø ext.','Cumple','Cierre máx.']]+[[i,g[0][0]['id'],g[0][0]['shore'],f"{g[0][0]['t']} mm",f"{g[0][0]['D']:.0f} mm",f"{sum(v[0]['pass'] for v in g)}/4",f"{max(v[0]['F'] for v in g):.1f} N"] for i,g in enumerate(ranking,1)],[38,65,58,65,65,65,115]); txt('Cumple = número de anchos que satisfacen simultáneamente las ventanas de presión, cierre y validez del modelo.')
    story.append(PageBreak()); heading('03 / COMPARATIVA','Dónde está el compromiso')
    fig,ax=plt.subplots(2,1,figsize=(10,7),layout='constrained'); labels=[g[0][0]['id'] for g in ranking]; xx=np.arange(len(labels))
    for j,w in enumerate(WIDTHS):
        ax[0].plot(xx,[g[j][0]['F'] for g in ranking],'.-',label=f'{w:g} mm'); ax[1].plot(xx,[g[j][0]['peak'] for g in ranking],'.-',label=f'{w:g} mm')
    for a,lim,lab in [(ax[0],MAX_CLOSE,'Cierre necesario [N]'),(ax[1],PMAX,'Presión máxima [bar]')]:
        a.axhline(lim,ls='--',color='gray',label='Límite'); a.set_xticks(xx,labels); a.set_ylabel(lab); a.grid(alpha=.2); a.legend(ncol=3,fontsize=8)
    img(fig,500,350); txt('Cada curva representa un ancho de tow. Todas las condiciones buscan la misma tracción. Valores por encima de la línea discontinua exceden la ventana de diseño.')
    vmax=max(PMAX,max(v[1].max()*10 for g in groups for v in g))
    for g in groups:
        story.append(PageBreak()); r=g[0][0]; heading('FICHA / '+r['id'],f"HF-{r['shore']}A · goma {r['t']} mm")
        txt(f"Ø exterior {r['D']:.0f} mm | E estimado {young(r['shore']):.2f} MPa | Tracción objetivo {FS*PULL:g} N | μ = {MU:g}")
        fig,axs=plt.subplots(2,2,figsize=(10,6),layout='constrained');
        for a,(v,p,x,y) in zip(axs.flat,g):
            im=a.pcolormesh(x,y,p*10,shading='auto',vmin=0,vmax=vmax,cmap='viridis'); a.axhline(v['w']/2,color='white',ls='--',lw=.8); a.axhline(-v['w']/2,color='white',ls='--',lw=.8); a.set(title=f"Tow {v['w']:g} mm | cierre {v['F']:.1f} N",xlabel='Avance [mm]',ylabel='Ancho [mm]')
        fig.colorbar(im,ax=axs,label='Presión [bar]',shrink=.8); img(fig,500,300)
        tab([['Tow mm','Cierre N','Media bar','Pico bar','Carga %','δ/t','a/t','Estado']]+[[f"{v['w']:g}",f"{v['F']:.1f}",f"{v['mean']:.2f}",f"{v['peak']:.2f}",f"{100*v['eta']:.0f}",f"{v['strain']:.2f}",f"{v['aspect']:.2f}",'OK' if v['pass'] else 'Revisar'] for v,*_ in g],[60,65,65,65,60,55,50,80]); txt('Mapas con escala común a todo el informe. Líneas blancas: bordes del tow. Revisar = al menos un límite incumplido; consultar CSV para convergencia y error.')
    def footer(c,d):
        c.setStrokeColor(colors.HexColor(teal)); c.line(45,34,550,34); c.setFont('Helvetica',8); c.setFillColor(colors.HexColor(gray)); c.drawString(45,22,'AFP / ADD   •   Estudio exploratorio HF'); c.drawRightString(550,22,str(d.page))
    SimpleDocTemplate(str(out/'informe_ADD.pdf'),pagesize=A4,leftMargin=42,rightMargin=42,topMargin=40,bottomMargin=45).build(story,onFirstPage=footer,onLaterPages=footer)
    print('PDF:',(out/'informe_ADD.pdf').resolve())
if __name__=='__main__': main()
