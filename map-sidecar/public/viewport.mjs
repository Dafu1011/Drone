export class MapViewport {
 constructor(bounds=[-500,-500,500,500]){this.bounds=[...bounds];}
 fit(bounds){this.bounds=[...bounds];}
 pan(east,north){this.bounds=this.bounds.map((v,i)=>v+(i%2?north:east));}
 zoom(factor,anchor){const b=this.bounds,w=b[2]-b[0];const scale=Math.max(10,Math.min(150000,w*factor))/w;this.bounds=b.map((v,i)=>anchor[i%2]+(v-anchor[i%2])*scale);}
}
