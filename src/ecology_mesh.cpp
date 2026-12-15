#include "ecology_mesh.hpp"

#include <stdexcept>

namespace voxel {
namespace {

constexpr double pi = 3.141592653589793;
constexpr double tau = 2 * pi;
constexpr Vec oakBark{.23,.154,.101}, birchBark{.59,.56,.49}, pineBark{.24,.162,.112};
constexpr Vec grassGreen{.154,.285,.065}, oakGreen{.089,.174,.049}, birchGreen{.133,.224,.062};
constexpr Vec pineGreen{.049,.102,.067}, shrubGreen{.102,.199,.058}, dryTint{.22,.257,.13};
constexpr Vec rockGray{.377,.337,.281};

double noise(std::uint32_t seed) {
    seed = (seed ^ (seed >> 16)) * 0x7feb352du;
    seed = (seed ^ (seed >> 15)) * 0x846ca68bu;
    return double((seed ^ (seed >> 16)) & 0xffffu) / 65535;
}
double smooth(double lo, double hi, double value) {
    const double t = std::clamp((value - lo) / (hi - lo), 0.0, 1.0);
    return t * t * (3 - 2*t);
}
std::uint8_t byte(double value) { return std::uint8_t(std::clamp(value, 0.0, 1.0) * 255 + .5); }
struct UV { float u{}, v{}; };

struct Builder {
    EcologyMeshes& mesh;
    unsigned pivot{};
    EcologySurface surface{EcologySurface::Flat};
    std::vector<ModelTube>* collisionTubes{};
    bool closeStoneBases{};

    unsigned joint(Vec center, double strength, unsigned parent, double phase, double flutter) {
        const auto level = mesh.pivots.at(parent).level + 1;
        if (mesh.pivots.size() >= 65536 || level > 4) throw std::runtime_error("Ecology pivot budget exceeded");
        mesh.pivots.push_back({{float(center.x),float(center.y),float(center.z)},float(strength),parent,
                               float(phase),float(flutter),level});
        return unsigned(mesh.pivots.size() - 1);
    }

    void vertex(Vec p, Vec n, Vec rgb, UV uv) {
        if (collisionTubes) return;
        const auto color = unsigned(byte(rgb.x)) | (unsigned(byte(rgb.y)) << 8) | (unsigned(byte(rgb.z)) << 16) | (254u << 24);
        mesh.vertices.push_back({{float(p.x),float(p.y),float(p.z)},{float(n.x),float(n.y),float(n.z)},
                                 {uv.u,uv.v},color,(unsigned(surface) << 16) | pivot});
    }

    void tri(Vec a, Vec b, Vec c, Vec tint, Vec normal, UV ua = {}, UV ub = {}, UV uc = {}) {
        vertex(a,normal,tint,ua); vertex(b,normal,tint,ub); vertex(c,normal,tint,uc);
    }

    void tube(Vec a, Vec b, double radius, double end, Vec tint, int sides) {
        if (collisionTubes) {
            collisionTubes->push_back({a, b, radius, end});
            return;
        }
        const Vec axis = unit(b-a);
        const Vec u = unit(cross(std::abs(axis.z)<.9 ? Vec{0,0,1} : Vec{0,1,0}, axis));
        const Vec v = cross(axis,u);
        for(int i=0;i<sides;++i) {
            const auto ring = [&](int j) { return u*std::cos(j*tau/sides)+v*std::sin(j*tau/sides); };
            const Vec n = ring(i), m = ring(i+1);
            const float s = float(i)/sides, next = float(i+1)/sides;
            const float lengthUv = float(length(b-a) / std::max(.24, radius*4));
            const Vec p = a+n*radius, q = a+m*radius, r = b+m*end, w = b+n*end;
            vertex(p,n,tint,{s,0}); vertex(q,m,tint,{next,0}); vertex(r,m,tint,{next,lengthUv});
            vertex(p,n,tint,{s,0}); vertex(r,m,tint,{next,lengthUv}); vertex(w,n,tint,{s,lengthUv});
        }
    }

    // Connected rings share a smooth cross-section, including the grooves in the bark.
    template<class Curve, class Radius>
    void woody(Curve curve, Radius radius, int rings, int sides, unsigned seed, Vec tint) {
        if (collisionTubes) {
            const int segments = std::min(4, rings);
            for (int i=0;i<segments;++i) {
                const double a=double(i)/segments, b=double(i+1)/segments;
                collisionTubes->push_back({curve(a),curve(b),radius(a),radius(b)});
            }
            return;
        }
        const Vec start=curve(0), axis=unit(curve(1)-start);
        const Vec reference=std::abs(axis.z)<.82 ? Vec{0,0,1} : Vec{0,1,0};
        const double phase=noise(seed)*tau;
        const double grainLength=length(curve(1)-start)/std::max(.25,4*radius(0));
        const auto profile=[&](double t,double a) {
            const Vec tangent=unit(curve(std::min(t+.002,1.0))-curve(std::max(t-.002,0.0)),axis);
            const Vec u=unit(cross(reference,tangent));
            const Vec v=cross(tangent,u);
            const double flare=std::pow(1-t,6)*.14*std::sin(5*a+phase);
            const double swirl=.32*std::sin(t*9+phase);
            const double ribs=.049*std::sin(9*a+1.8*t+phase+swirl)+.025*std::sin(17*a-3*t-phase);
            return curve(t)+(u*std::cos(a)+v*std::sin(a))*radius(t)*(1+flare+ribs);
        };
        struct RingVertex { Vec p,n,color; UV uv; };
        std::vector<RingVertex> samples;
        samples.reserve(std::size_t(rings+1)*(sides+1));
        for (int y=0;y<=rings;++y) for (int x=0;x<=sides;++x) {
            const double t=double(y)/rings,a=tau*(x%sides)/sides;
            const Vec across=profile(t,a+.008)-profile(t,a-.008);
            const Vec along=profile(std::min(1.0,t+.004),a)-profile(std::max(0.0,t-.004),a);
            const double grain=.93+.082*std::sin(9*a+2*t+phase)+.06*std::sin(t*23-3*a+phase);
            samples.push_back({profile(t,a),unit(cross(across,along)),tint*grain,{float(x)/sides,float(t*grainLength)}});
        }
        const auto emit=[&](int y,int x) {
            const auto& p=samples[std::size_t(y)*(sides+1)+x];
            vertex(p.p,p.n,p.color,p.uv);
        };
        for (int y=0;y<rings;++y) for (int x=0;x<sides;++x) {
            emit(y,x); emit(y,x+1); emit(y+1,x+1);
            emit(y,x); emit(y+1,x+1); emit(y+1,x);
        }
    }

    // The lobes, curvature and center ridge are actual leaf geometry.
    void lamina(Vec origin,Vec direction,double lengthM,double width,Vec tint,unsigned seed,PlantKind kind,unsigned tier) {
        surface=EcologySurface::Flat;
        const Vec forward=unit(direction);
        const Vec side=unit(cross(forward,Vec{0,0,1}),{0,1,0});
        const Vec normal=unit(cross(side,forward));
        const int segments=tier==0?4:tier==1?3:2,columns=2;
        const bool maple=kind==PlantKind::Maple,birch=kind==PlantKind::Birch,willow=kind==PlantKind::Willow;
        const bool fern=kind==PlantKind::Fern;
        const double wave=noise(seed+29)*tau;
        struct LeafVertex { Vec p,n,color; };
        const auto point=[&](double t,double u) {
            const double belly=t==0||t==1?0:std::pow(std::sin(pi*t),willow?.82:fern?.95:.65)*(1.20-.34*t);
            const double lobes=1+(maple?.32:birch?.13:.095)*std::sin((maple?7:birch?18:8)*pi*t+.48*u);
            const double curve=.19*t*t+.052*std::sin(t*pi)+.055*std::sin(4*t+wave)*t*t;
            const double twist=(.12+.19*noise(seed+19))*u*std::sin(4*t+wave);
            return origin+forward*(lengthM*t)+side*(width*belly*(u*lobes+.11*std::sin(5*t+wave)))+
                   normal*(lengthM*curve+width*belly*(.31*(1-u*u)+twist));
        };
        LeafVertex grid[10][5];
        for (int y=0;y<=segments;++y) for (int x=0;x<=columns;++x) {
            const double t=double(y)/segments,u=2.0*x/columns-1;
            const Vec along=point(std::min(1.0,t+.012),u)-point(std::max(0.0,t-.012),u);
            const Vec widthVector=point(t,u+.012)-point(t,u-.012);
            const double veins=.036*std::cos(t*54-10*std::abs(u))+.14*(1-std::min(1.0,4*std::abs(u)));
            grid[y][x]={point(t,u),unit(cross(widthVector,along),normal),tint*(.90+veins+.09*t)};
        }
        const auto emit=[&](int y,int x) { const auto& p=grid[y][x]; vertex(p.p,p.n,p.color,{}); };
        for (int y=0;y<segments;++y) for (int x=0;x<columns;++x) {
            if (y>0) { emit(y,x); emit(y,x+1); emit(y+1,x+1); }
            if (y+1<segments) { emit(y,x); emit(y+1,x+1); emit(y+1,x); }
        }
    }

    void blade(Vec root, Vec rise, Vec lean, Vec side, double width, double thickness, Vec tint, unsigned tier) {
        const int sides = tier == 2 ? 3 : 4;
        const int rings = 3 - int(tier);
        std::array<std::array<Vec,4>,3> section;
        for (int row=0; row<rings; ++row) {
            const double t = double(row) / rings;
            const Vec center = root + rise*t + lean*(t*t);
            const Vec tangent = unit(rise + lean*(2*t));
            const Vec ridge = unit(cross(tangent,side));
            const double profile = (1-t) * (1+.55*t);
            for (int i=0; i<sides; ++i) {
                const double angle = tau*i/sides + (sides == 3 ? pi/6 : 0);
                section[row][i] = center + side*(width*profile*std::cos(angle)) + ridge*(thickness*profile*std::sin(angle));
            }
        }
        const auto face = [&](Vec a, Vec b, Vec c, Vec color) { tri(a,b,c,color,unit(cross(b-a,c-a))); };
        for (int i=1; i<sides-1; ++i) face(section[0][0],section[0][i+1],section[0][i],tint*.66);
        for (int i=0; i<sides; ++i) {
            const int next = (i+1)%sides;
            for (int row=1; row<rings; ++row) {
                const auto color = tint*(.77+.20*row/rings);
                face(section[row-1][i],section[row-1][next],section[row][next],color);
                face(section[row-1][i],section[row][next],section[row][i],color);
            }
            face(section[rings-1][i],section[rings-1][next],root+rise+lean,tint*1.08);
        }
    }

    void grass(PlantKind kind, unsigned tier) {
        const bool carpet = kind == PlantKind::Carpet, flowers = kind == PlantKind::Meadow;
        const bool clover = kind == PlantKind::Clover, tussock = kind == PlantKind::Tussock;
        const int blades = tier == 0 ? (carpet ? 17 : tussock ? 19 : 13) : tier == 1 ? 7 : 5;
        const auto baseTint = (tussock ? Vec{.25,.335,.078} : clover ? Vec{.15,.32,.083} : grassGreen);
        surface = EcologySurface::Flat;
        for(int i=0;i<blades;++i) {
            const auto seed = unsigned(i + unsigned(kind)*97);
            const double a = i*2.39996323, r = .04 + (carpet?.31:.67)*std::sqrt(noise(seed+17));
            const Vec along{std::cos(a),std::sin(a),0}, crosswise{-along.y,along.x,0};
            const Vec root = along*r - Vec{0,0,.06};
            const double height = (carpet?.61:clover?.30:tussock?.84:.67) * (.56+.77*noise(seed+117));
            const double width = (tussock?.024:carpet?.021:.027) * (.74+.47*noise(seed+311)) * (1+.61*tier);
            const Vec rise{0,0,height};
            const Vec lean = along*(height*(.18+.59*noise(seed+151))) + crosswise*(height*(noise(seed+213)-.5)*.22);
            const Vec tip = root+rise+lean;
            const Vec tint = baseTint * (.72 + .51*noise(seed+181)) + Vec{.045,.022,0}*noise(seed+263);
            pivot = joint(root, .78 + .35*noise(seed+15),0,0,0);
            blade(root,rise,lean,crosswise,width,width*.24,tint,tier);
            if (clover && i%2==0) {
                for(int petal=0; petal<3; ++petal) {
                    const double k=a+tau*petal/3;
                    const Vec ray{std::cos(k),std::sin(k),0};
                    blade(tip,ray*.126,Vec{0,0,.029},cross(Vec{0,0,1},ray),.045,.009,tint,tier+1 > 2 ? 2 : tier+1);
                }
            } else if (flowers && i%(tier?3:4)==0) {
                const Vec bloom=tip+Vec{0,0,.17};
                blade(root,rise+Vec{0,0,.17},lean,crosswise,.012,.009,tint,tier);
                const Vec petals= i%3==0 ? Vec{.91,.74,.22} : i%3==1 ? Vec{.88,.86,.72} : Vec{.50,.31,.74};
                blade(bloom-Vec{0,0,.013},Vec{0,0,.039},{},crosswise,.023,.021,Vec{.74,.45,.07},2);
                for(int petal=0;petal<6;++petal) {
                    const double k=petal*tau/6;
                    const Vec ray{std::cos(k),std::sin(k),0};
                    blade(bloom+ray*.016,ray*.079,Vec{0,0,.013},cross(Vec{0,0,1},ray),.023,.008,petals,2);
                }
            }
        }
    }

    void seedHead(Vec base, Vec rise, Vec side, double width, Vec tint, unsigned tier) {
        const int steps=tier==0?5:tier==1?3:2, sides=tier==0?6:4;
        const Vec axis=unit(rise), ridge=cross(axis,side);
        const auto radial=[&](int k) { return side*std::cos(tau*k/sides)+ridge*std::sin(tau*k/sides); };
        const auto sample=[&](int row,int k) {
            const double t=double(row)/steps;
            if (row==0 || row==steps) return base+rise*t;
            return base+rise*t+radial(k)*(width*std::pow(std::sin(pi*t),.76)*(1.18-.53*t));
        };
        const auto emit=[&](int row,int k) {
            const Vec normal=unit(radial(k)*.52+axis*(.71+.19*row/steps));
            vertex(sample(row,k),normal,tint*(.73+.31*row/steps),{});
        };
        for (int j=0;j<sides;++j) {
            const int k=(j+1)%sides;
            emit(0,k); emit(1,k); emit(1,j);
            for (int i=1;i<steps-1;++i) {
                emit(i,j); emit(i,k); emit(i+1,k);
                emit(i,j); emit(i+1,k); emit(i+1,j);
            }
            emit(steps-1,j); emit(steps-1,k); emit(steps,j);
        }
    }

    void foxtailSpike(Vec base,Vec axis,Vec side,double length,double width,Vec tint,
                      unsigned seed,unsigned tier) {
        seedHead(base,axis*length,side,width*(tier==2?.89:.61),tint*.81,tier);
        const int spikelets=tier==0?40:tier==1?14:4;
        const Vec ridge=cross(axis,side);
        for (int i=0;i<spikelets;++i) {
            const double t=(i+.56)/spikelets;
            const double spin=i*2.39996323+noise(seed+21)*tau;
            const Vec radial=side*std::cos(spin)+ridge*std::sin(spin);
            const double taper=std::pow(std::sin(pi*t),.39);
            const Vec root=base+axis*(length*t)+radial*(width*.59*taper);
            const Vec rise=axis*(.014+.015*taper)+radial*(.008+.009*taper);
            const Vec across=cross(axis,radial);
            const Vec color=tint*(.79+.28*noise(seed+53*i))+
                            Vec{.032,.023,.006}*(.22+.78*t);
            seedHead(root,rise,across,width*(.19+.13*taper),color,2);
            if (tier>0 && (tier==2 || i%2)) continue;
            const double reach=.017+.014*noise(seed+17*i+8);
            blade(root+rise*.74,axis*(reach*.82),radial*reach,across,.0018,.0012,
                  color*(1.02+.17*noise(seed+19*i)),2);
        }
    }

    void flowering(PlantKind kind, unsigned tier) {
        const bool plume=kind==PlantKind::Silvergrass, rush=kind==PlantKind::Rush;
        const bool lupine=kind==PlantKind::Lupine, iris=kind==PlantKind::Iris;
        const bool foxtail=kind==PlantKind::Foxtail;
        const double height=plume?1.80:rush?1.43:lupine?1.04:iris?.90:foxtail?1.47:1.26;
        const Vec leaf=plume?Vec{.252,.297,.099}:rush?Vec{.162,.266,.100}:
                       foxtail?Vec{.235,.350,.083}:Vec{.118,.234,.089};
        const int stems=tier==0?(plume?9:7):tier==1?4:2;
        const int leaves=tier==0?3:tier==1?2:1;
        surface=EcologySurface::Flat;
        for (int i=0;i<stems;++i) {
            const unsigned seed=53*unsigned(i+1)+unsigned(kind)*137;
            const double angle=i*2.39996323;
            const Vec ray{std::cos(angle),std::sin(angle),0}, across{-ray.y,ray.x,0};
            const Vec root=ray*(.08+.18*noise(seed+1))-Vec{0,0,.07};
            const double h=height*(.64+.44*noise(seed+3));
            const Vec rise{0,0,h};
            const Vec lean=ray*h*(plume?.29:rush?.12:.21);
            const auto axis=[&](double t) { return root+rise*t+lean*t*t; };
            pivot=joint(root,plume?.23:rush?.19:foxtail?.43:.37,0,0,0);
            blade(root,rise,lean,across,foxtail?.012:plume?.015:.019,.009,leaf,tier);
            for (int j=0;j<leaves;++j) {
                const double spin=angle+2.39996323*j;
                const Vec leafRay{std::cos(spin),std::sin(spin),0};
                const auto side=cross(Vec{0,0,1},leafRay);
                const auto base=axis(.08+.16*j);
                const auto spread=leafRay*(iris?.22:plume?.41:.258);
                blade(base,Vec{0,0,h*(iris?.68:.38)},spread,side,
                      iris?.049:plume?.031:.039,.007,leaf*(.85+.30*noise(seed+j)),tier);
            }
            const Vec top=axis(1);
            if (foxtail) {
                const Vec direction=unit(rise+lean*2+ray*.17);
                const double length=.172+.107*noise(seed+31);
                const Vec center=top-direction*(length*.31);
                const double ripe=noise(seed+61);
                const Vec color=(Vec{.44,.43,.137}+Vec{.19,.062,.018}*ripe)*(.83+.31*noise(seed+51));
                foxtailSpike(center,direction,across,length,.022+.009*noise(seed+27),color,seed,tier);
            } else if (plume || rush) {
                const Vec color=plume?Vec{.71,.626,.477}:Vec{.246,.146,.069};
                const Vec feather=unit(rise+lean*2)*(plume?.39+.11*noise(seed+32):.26);
                seedHead(top-feather*.52,feather,across,plume?.042:.031,color,tier);
                const int awns=plume?(tier==0?13:tier==1?5:2):0;
                for (int j=0;j<awns;++j) {
                    const double phase=angle+2.39996323*j;
                    const Vec outward{std::cos(phase),std::sin(phase),0};
                    const double t=double(j)/awns;
                    blade(top+feather*(t*.66-.39),feather*(.54-.29*t),outward*(.066-.041*t),
                          cross(Vec{0,0,1},outward),.004+.007*(1-t),.003,color*(.92+.15*noise(seed+j+41)),2);
                }
            } else {
                const int buds=tier==0?(iris?6:14):tier==1?(iris?5:8):4;
                const Vec color=lupine?Vec{.235,.168,.463}:iris?Vec{.390,.245,.477}:Vec{.622,.425,.077};
                for (int j=0;j<buds;++j) {
                    const double spin=angle+2.39996323*j;
                    const Vec outward{std::cos(spin),std::sin(spin),0};
                    const double t=double(j)/buds;
                    const Vec base=iris?top+outward*.015:top+Vec{0,0,t*.25-.13};
                    const double spread=iris?.145:lupine?.091-.047*t:.16-.072*t;
                    blade(base,outward*spread,Vec{0,0,iris?(j%2?.064:-.033):.027},
                          cross(Vec{0,0,1},outward),iris?.065:lupine?.033:.034,.011,
                          color*(.83+.38*noise(seed+80+j)),tier==0 && iris?1:2);
                }
            }
        }
    }

    // Main stem, side shoot and each visible leaf all retain local pivots.
    void shoot(Vec base,Vec tip,unsigned parent,unsigned seed,unsigned tier,PlantKind kind,
               Vec tint,EcologySurface wood,double radius,double leafSize) {
        const bool pine=kind==PlantKind::Pine, willow=kind==PlantKind::Willow, dry=kind==PlantKind::DryScrub;
        const Vec along=unit(tip-base);
        const Vec lateral=unit(cross(along,{0,0,1}),{1,0,0});
        const Vec transverse=cross(along,lateral);
        const Vec curl=(Vec{0,0,willow?.16:.1}+lateral*(noise(seed+51)-.5)*.27)*length(tip-base);
        const auto shape=[&](double t) { return base+(tip-base)*t+curl*(4*t*(1-t)); };
        const unsigned twig=joint(base,pine?.13:.17,parent,noise(seed+31)*tau,.23);
        pivot=twig;
        surface=wood;
        const auto taper=[&](double t) { return radius*(1-.91*t); };
        if (collisionTubes) {
            if (radius>=.027) woody(shape,taper,2,6,seed,tint);
            return;
        }
        woody(shape,taper,tier==0?3:2,tier==0?6:4,seed,tint*.55);
        const int fullLeaves=pine?16:kind==PlantKind::Fern?20:22;
        const int leaves=tier==0?fullLeaves:tier==1?12:8;
        // Coarse LODs lose whole branches and twigs as well as individual leaves.
        // Give the remaining blades more area and simplify their silhouettes.
        const double spread=tier==0?1:tier==1?2.04:2.83;
        const double needleWidth=pine?(tier==0?.047:tier==1?.064:.078):.050;
        for (int i=0;i<leaves;++i) {
            const int index=i*fullLeaves/leaves;
            const unsigned k=seed+unsigned(index)*47;
            const double t=(index+.4+.27*noise(k+3))/fullLeaves;
            const Vec attach=shape(.12+.88*t);
            const double turn=index*2.39996323+.8*noise(k+41);
            const Vec side=lateral*std::cos(turn)+transverse*std::sin(turn);
            const double up=willow?-.65+.43*noise(k+5):-.35+.76*noise(k+5);
            const Vec aim=unit(along*(.22+.54*t)+side*(.58+.30*noise(k+7))+Vec{0,0,up});
            const double size=leafSize*(.53+.84*noise(k+9))*(1-.31*t)*spread;
            const Vec color=tint*(.63+.59*noise(k+11))+Vec{.026,.020,.004}*noise(k+15);
            const Vec anchor=attach;
            pivot=joint(anchor,pine?.13:.25+.11*noise(k+17),twig,noise(k+29)*tau,pine?.40:.76);
            if (pine || dry) {
                surface=EcologySurface::Flat;
                const int needles=pine?(tier==0?8:tier==1?4:3):(tier==0?4:3);
                for (int needle=0;needle<needles;++needle) {
                    const double fan=.20*(needle-(needles-1)*.5);
                    const Vec s=unit(aim+side*fan+Vec{0,0,.58*(noise(k+needle)-.5)});
                    const Vec root=anchor+along*(size*.15*noise(k+17*needle));
                    blade(root,s*size*(.68+.49*noise(k+31*needle)),Vec{0,0,.021},
                          unit(cross(s,{0,0,1}),side),size*needleWidth,size*.015,color,2);
                }
            } else {
                const double aspect=willow?(tier==0?.098:.12):kind==PlantKind::Birch?.265:kind==PlantKind::Fern?.209:.33;
                lamina(anchor,aim,size,size*aspect,color,k,kind,tier);
                if (tier<2 && kind==PlantKind::BerryShrub && index%6==1) {
                    const auto center=anchor+aim*.042-Vec{0,0,.032};
                    const double r=.019+.009*noise(k+37);
                    const Vec top=center+Vec{0,0,r},bottom=center-Vec{0,0,r};
                    for (int j=0;j<6;++j) {
                        const double a=j*tau/6,b=(j+1)*tau/6;
                        const Vec q=center+Vec{r*std::cos(a),r*std::sin(a),0};
                        const Vec p=center+Vec{r*std::cos(b),r*std::sin(b),0};
                        const Vec pigment{.43,.039,.028};
                        tri(q,p,top,pigment,unit(cross(p-q,top-q)));
                        tri(p,q,bottom,pigment*.76,unit(cross(q-p,bottom-p)));
                    }
                }
            }
        }
    }

    void bush(PlantKind kind,unsigned tier) {
        const bool fern=kind==PlantKind::Fern,dry=kind==PlantKind::DryScrub;
        const Vec tint=dry?dryTint:fern?Vec{.105,.205,.047}:shrubGreen;
        const unsigned root=joint({},.075,0,.3,.08);
        for (int i=0;i<(fern?12:15);++i) {
            if (i%(tier==0?1:tier==1?2:4)!=0) continue;
            const unsigned seed=unsigned(i+83);
            const double a=i*2.39996323+.49*noise(seed+8), r=.28+.86*noise(seed+7);
            const Vec direction{std::cos(a),std::sin(a),0},side{-direction.y,direction.x,0};
            const Vec base=direction*(r*.07)-Vec{0,0,.10};
            const Vec tip=direction*r+Vec{0,0,(fern?.35:.58)+.60*noise(seed+97)};
            const auto stem=[&](double t) {
                return base+(tip-base)*t+Vec{0,0,(fern?.34:.2)*std::sin(pi*t)};
            };
            surface=EcologySurface::Bark;
            const unsigned branch=joint(base,fern?.19:.15,root,a,.12);
            pivot=branch;
            woody(stem,[](double t){return .039*(1-.93*t);},tier==0?6:3,tier==0?8:5,seed,oakBark);
            const int shoots=fern?9:6;
            for (int j=0;j<shoots;j+=(tier==0?1:tier==1?2:3)) {
                const double t=(j+1.0)/(shoots+1);
                const double spread=(fern?.36:.46)*std::sin(pi*(.15+t*.82));
                const Vec start=stem(t),end=start+side*(j%2?spread:-spread)+direction*(.14+.14*t)+
                    Vec{0,0,fern?-.06:.20+.15*noise(seed+j)};
                shoot(start,end,branch,seed+unsigned(j)*61,tier,kind,tint,EcologySurface::Bark,.011,
                      fern?.145:dry?.112:.159);
            }
        }
    }

    void tree(PlantKind kind,unsigned tier) {
        const bool birch=kind==PlantKind::Birch,pine=kind==PlantKind::Pine;
        const bool maple=kind==PlantKind::Maple,willow=kind==PlantKind::Willow;
        const double h=pine?10.7:birch?10.2:maple?7.1:willow?7.6:8.4;
        const double width=pine?2.62:birch?2.37:maple?4.19:willow?3.86:3.58;
        const Vec bark=pine?pineBark:birch?birchBark:oakBark;
        const Vec tint=pine?pineGreen:birch?birchGreen:maple?Vec{.268,.114,.031}:willow?Vec{.112,.174,.060}:oakGreen;
        const auto wood=birch?EcologySurface::BirchBark:EcologySurface::Bark;
        const unsigned root=joint({},pine?.046:birch?.064:.041,0,.6,.038);
        const auto trunk=[&](double t) {
            return Vec{(maple?-1.15:willow?.68:birch?.37:.23)*t*t,
                       (maple?.43:.21)*std::sin(4*t)*t,(h+.32)*t-.32};
        };
        const auto trunkRadius=[&](double t) {
            const double thick=birch?.22:pine?.26:.4;
            return .018+thick*std::pow(1-t,.91)*(.91+.31*std::exp(-17*t)+.054*std::sin(t*18));
        };
        pivot=root;
        surface=wood;
        woody(trunk,trunkRadius,tier==0?28:tier==1?14:6,tier==0?24:tier==1?16:9,17+unsigned(kind),bark);
        if (tier==0) for (int i=0;i<7;++i) {
            const unsigned seed=unsigned(i)*49+83;
            const double a=tau*i/7+.32*noise(seed),r=(birch?.62:.94)*(.78+.52*noise(seed+9));
            const Vec start=trunk(.069),tip{r*std::cos(a),r*std::sin(a),-.23};
            const auto curve=[&](double t) {return start+(tip-start)*t+Vec{0,0,.16*std::sin(pi*t)};};
            woody(curve,[&](double t){return (birch?.08:.15)*(1-.97*t);},6,8,seed,bark*.88);
        }
        const int branches=pine?34:birch?30:32;
        for (int i=0;i<branches;++i) {
            if (i%(tier==0?1:tier==1?2:3)!=0) continue;
            const unsigned seed=unsigned(i)*601+7+unsigned(kind)*29;
            const double f=double(i)/branches;
            const double t=(pine?.21:.30)+(pine?.75:.65)*f+(noise(seed+5)-.5)*.054;
            const double a=i*2.39996323+(noise(seed+7)-.5)*1.02;
            const Vec outward{std::cos(a),std::sin(a),0},side{-outward.y,outward.x,0};
            const double taper=pine?1.14-1.02*f:std::pow(std::sin(pi*(.19+.77*f)),.83);
            const double lengthM=width*taper*(.63+.48*noise(seed+23));
            const Vec start=trunk(t);
            const double rise=pine?-.29+(noise(seed+28)-.26)*.61:willow?.09+.32*noise(seed+28):.08+.73*noise(seed+28);
            const auto branchCurve=[&](double b) {
                return start+outward*(lengthM*b)+side*(lengthM*.35*b*b*(noise(seed+42)-.37))+
                    Vec{0,0,lengthM*(rise*b+.20*std::sin(pi*b))};
            };
            surface=wood;
            const unsigned branch=joint(start,pine?.11:.12,root,a,.09);
            pivot=branch;
            const double girth=(birch?.108:.136)*(1-.71*f)*(.83+.35*noise(seed+11));
            woody(branchCurve,[&](double b){return .008+girth*std::pow(1-b,1.18);},
                  tier==0?10:tier==1?6:3,tier==0?10:tier==1?8:5,seed,bark);
            const Vec color=tint*(.83+.38*noise(seed+53));
            const int shoots=pine?12:9;
            for (int j=0;j<shoots;j+=(tier==0?1:tier==1?2:3)) {
                const unsigned k=seed+unsigned(j)*59;
                const double b=(j+1.0)/(shoots+1);
                const Vec base=branchCurve(.28+.69*b);
                const double extension=std::max(pine?.32:.42,lengthM*(.53-.28*b))*(.77+.55*noise(k+11));
                const double lift=willow?-.61-.42*noise(k+15):pine?-.12+.34*noise(k+15):.37+.63*noise(k+15);
                const Vec aim=unit(outward*(.39+.33*b)+side*(j%2?.69:-.69)+Vec{0,0,lift});
                const double lengthToTip=willow?extension*1.48:extension;
                const double leafSize=(pine?.265:willow?.33:birch?.253:.35)*(.82+.34*noise(k+19));
                shoot(base,base+aim*lengthToTip,branch,k,tier,kind,color,wood,
                      girth*(.35-.16*b),leafSize);
            }
        }
    }


    void treeImpostor(PlantKind kind) {
        const bool birch=kind==PlantKind::Birch,pine=kind==PlantKind::Pine;
        const bool maple=kind==PlantKind::Maple,willow=kind==PlantKind::Willow;
        const double h=pine?10.7:birch?10.2:maple?7.1:willow?7.6:8.4;
        const double width=pine?2.62:birch?2.37:maple?4.19:willow?3.86:3.58;
        const Vec bark=pine?pineBark:birch?birchBark:oakBark;
        const Vec tint=pine?pineGreen:birch?birchGreen:maple?Vec{.268,.114,.031}:willow?Vec{.112,.174,.060}:oakGreen;
        const auto wood=birch?EcologySurface::BirchBark:EcologySurface::Bark;
        const double thick=birch?.22:pine?.26:.4;
        const Vec lean{(maple?-1.15:willow?.68:birch?.37:.23),(maple?.43:.21)*std::sin(2.4),0};
        pivot=0;
        surface=wood;
        tube({0,0,-.32},lean*.45+Vec{0,0,h*(pine?.42:.56)},thick*1.12,thick*.45,bark,4);
        surface=EcologySurface::Flat;
        constexpr int sides=6;
        const unsigned baseSeed=131u*unsigned(kind)+19u;
        const Vec crownCenter=lean*.65+Vec{0,0,h*(pine?.52:.64)};
        const auto ringPoint=[&](int r,int j,double zFrac,double rScale) {
            const int k=j%sides;
            const unsigned s=baseSeed+unsigned(r*37+k*13);
            const double a=tau*k/sides+r*.32+(noise(s)-.5)*.28;
            const double rad=width*rScale*(.86+.28*noise(s+7));
            const double z=h*zFrac+(.06*h*(noise(s+11)-.5));
            return lean*(zFrac*zFrac)+Vec{rad*std::cos(a),rad*std::sin(a),z};
        };
        const auto emitFace=[&](Vec a,Vec b,Vec c,double shadeA,double shadeB,double shadeC) {
            const Vec na=unit(a-crownCenter,{0,0,1});
            const Vec nb=unit(b-crownCenter,{0,0,1});
            const Vec nc=unit(c-crownCenter,{0,0,1});
            vertex(a,na,tint*shadeA,{});
            vertex(b,nb,tint*shadeB,{});
            vertex(c,nc,tint*shadeC,{});
        };
        if (pine) {
            const Vec bottom=lean*.05+Vec{0,0,h*.20};
            const Vec apex=lean+Vec{0,0,h*1.05};
            std::array<Vec,sides> r0,r1;
            for (int j=0;j<sides;++j) {
                r0[j]=ringPoint(0,j,.24,1.02);
                r1[j]=ringPoint(1,j,.60,.62);
            }
            for (int j=0;j<sides;++j) {
                const int n=(j+1)%sides;
                emitFace(bottom,r0[n],r0[j],.60,.74,.74);
                emitFace(r0[j],r0[n],r1[n],.76,.76,.94);
                emitFace(r0[j],r1[n],r1[j],.76,.94,.94);
                emitFace(r1[j],r1[n],apex,.94,.94,1.12);
            }
        } else {
            const double skirtZ=willow?.26:.35;
            const Vec bottom=lean*.12+Vec{0,0,h*skirtZ};
            const Vec apex=lean+Vec{0,0,h*1.08};
            std::array<Vec,sides> r0,r1,r2;
            for (int j=0;j<sides;++j) {
                r0[j]=ringPoint(0,j,skirtZ+.08,.82);
                r1[j]=ringPoint(1,j,.64,1.04);
                r2[j]=ringPoint(2,j,.90,.74);
            }
            for (int j=0;j<sides;++j) {
                const int n=(j+1)%sides;
                emitFace(bottom,r0[n],r0[j],.62,.74,.74);
                emitFace(r0[j],r0[n],r1[n],.74,.74,.92);
                emitFace(r0[j],r1[n],r1[j],.74,.92,.92);
                emitFace(r1[j],r1[n],r2[n],.92,.92,1.04);
                emitFace(r1[j],r2[n],r2[j],.92,1.04,1.04);
                emitFace(r2[j],r2[n],apex,1.04,1.04,1.14);
            }
        }
    }

    void rock(PlantKind kind, unsigned tier) {
        surface=EcologySurface::Rock;
        pivot=0;
        const int stones=kind==PlantKind::Pebbles?(tier==0?9:tier==1?6:3):1;
        const int sides=tier==0?12:tier==1?8:5;
        for(int i=0;i<stones;++i) {
            const double angle=i*2.39996323, displacement=i?.23+.55*noise(unsigned(41+i*23)):0;
            const Vec center{std::cos(angle)*displacement,std::sin(angle)*displacement,0};
            const double size=kind==PlantKind::Boulder?1.05:kind==PlantKind::Shale?.52:.135+.095*noise(unsigned(i+83));
            const double height=size*(kind==PlantKind::Shale?.57:.91);
            const Vec hue=rockGray*(.80+.36*noise(unsigned(i+19)));
            const auto ring=[&](int r,int j) {
                const auto k=unsigned(j%sides),seed=unsigned(i*65+r*61)+k*27;
                const auto a=k*tau/sides+r*.17+angle;
                const auto radius=size*(r==0?.67:r==1?.98:.57)*(.77+.43*noise(seed));
                const auto z=height*(r==0?-.11:r==1?.32+.21*noise(seed+1):.66+.37*noise(seed+1));
                return center+Vec{std::cos(a)*radius*1.38,std::sin(a)*radius*.89,z};
            };
            for(int j=0;j<sides;++j) {
                const auto emit=[&](Vec a,Vec b,Vec c) {
                    const auto n=unit(cross(b-a,c-a));
                    tri(a,b,c,hue* (.83+.28*noise(unsigned(i*69+j))),n,
                        {float(a.x),float(a.z+a.y*.5)},{float(b.x),float(b.z+b.y*.5)},{float(c.x),float(c.z+c.y*.5)});
                };
                for(int r=0;r<2;++r) {
                    emit(ring(r,j),ring(r,j+1),ring(r+1,j));
                    emit(ring(r,j+1),ring(r+1,j+1),ring(r+1,j));
                }
                emit(ring(2,j),ring(2,j+1),center+Vec{.11*size,-.07*size,height*.94});
                if (closeStoneBases) emit(ring(0,j+1),ring(0,j),center-Vec{0,0,.11*height});
            }
        }
    }

    void species(PlantKind kind, unsigned tier) {
        if (kind<=PlantKind::Carpet) grass(kind,tier);
        else if (kind<=PlantKind::BerryShrub) bush(kind,tier);
        else if (ecologyTree(kind)) tree(kind,tier);
        else if (ecologyRock(kind)) rock(kind,tier);
        else flowering(kind,tier);
    }
};

std::vector<std::uint8_t> ecologyTexture(EcologySurface material,unsigned edge) {
    std::vector<std::uint8_t> result(std::size_t(edge)*edge*4);
    for (unsigned y=0;y<edge;++y) for (unsigned x=0;x<edge;++x) {
        const double u=(x+.5)/edge-.5,v=.5-(y+.5)/edge;
        const double grain=noise(x+y*edge);
        double tone;
        if (material==EcologySurface::Rock) {
            const double band=std::sin(36*v+4*std::sin(17*u+3*v));
            tone=.79+.10*band+.09*grain+.07*std::sin(67*u-21*v);
        } else {
            const double ridge=std::sin(101*u+2.8*std::sin(15*v+13*u)+.68*std::sin(51*u-12*v));
            const double fiber=std::sin(330*u+2.0*std::sin(63*v));
            if (material==EcologySurface::BirchBark) {
                const double wrinkle=std::pow(std::max(0.0,std::sin(132*v+6*std::cos(13*u)+.8*fiber)),10);
                tone=.88+.09*ridge+.06*grain-.62*wrinkle*smooth(-.7,.75,std::sin(37*u+24*v));
            } else {
                tone=.64+.23*ridge+.11*fiber+.12*grain-.29*std::pow(std::max(0.0,-ridge),10);
            }
        }
        const auto i=(std::size_t(y)*edge+x)*4;
        result[i]=result[i+1]=byte(tone);
        result[i+2]=byte(.93*tone);
        result[i+3]=255;
    }
    return result;
}

} // namespace

EcologyMeshes makeEcologyMeshes() {
    EcologyMeshes output{};
    output.pivots.push_back({});
    Builder builder{output};
    for(unsigned tier=0;tier<ecologyTiers;++tier) for(unsigned index=0;index<plantKinds;++index) {
        auto& range=output.ranges[tier*plantKinds+index];
        range.first=std::uint32_t(output.vertices.size());
        builder.species(PlantKind(index),tier);
        range.count=std::uint32_t(output.vertices.size())-range.first;
    }
    return output;
}

EcologyMeshes makeEcologyMesh(PlantKind kind, unsigned tier) {
    if (unsigned(kind)>=plantKinds || tier>=ecologyTiers) throw std::invalid_argument("Invalid ecology mesh request");
    EcologyMeshes mesh{};
    mesh.pivots.emplace_back();
    Builder{mesh}.species(kind,tier);
    mesh.ranges[tier*plantKinds+unsigned(kind)].count=std::uint32_t(mesh.vertices.size());
    return mesh;
}

EcologyMeshes makeEcologyImpostorMesh(PlantKind kind) {
    if (unsigned(kind)>=plantKinds) throw std::invalid_argument("Invalid ecology impostor request");
    EcologyMeshes mesh{};
    mesh.pivots.emplace_back();
    if (ecologyTree(kind)) Builder{mesh}.treeImpostor(kind);
    return mesh;
}

std::shared_ptr<const ModelAsset> makeEcologyCollisionAsset(PlantKind kind, double finest, double coarsest) {
    EcologyMeshes mesh{};
    mesh.pivots.emplace_back();
    Builder builder{mesh};
    if (ecologyTree(kind)) {
        std::vector<ModelTube> tubes;
        builder.collisionTubes = &tubes;
        builder.tree(kind, 0);
        return ModelAsset::fromCollisionGeometry(std::move(tubes),{},finest>0?finest:.0625,coarsest>0?coarsest:.25);
    }
    if (kind>=PlantKind::Fern && kind<=PlantKind::BerryShrub) {
        std::vector<ModelTube> tubes;
        builder.collisionTubes=&tubes;
        builder.bush(kind,0);
        return ModelAsset::fromCollisionGeometry(std::move(tubes),{},finest>0?finest:.015625,coarsest>0?coarsest:.0625);
    }
    if (!ecologyRock(kind)) throw std::invalid_argument("Ecology species has no solid collider");
    builder.closeStoneBases = true;
    builder.rock(kind, 0);
    std::vector<Triangle> triangles;
    for (std::size_t i = 0; i < mesh.vertices.size(); i += 3) {
        Triangle tri{};
        for (unsigned corner = 0; corner < 3; ++corner) {
            const auto& p = mesh.vertices[i + corner].position;
            tri.vertices[corner] = {p[0], p[1], p[2]};
        }
        triangles.push_back(tri);
    }
    return ModelAsset::fromCollisionGeometry({},std::move(triangles),finest>0?finest:.03125,coarsest>0?coarsest:.125);
}

ModelTransform ecologyModelTransform(const EcologyGpuInstance& instance) {
    const Vec position{double(instance.hi[0]) + instance.lo[0], double(instance.hi[1]) + instance.lo[1],
                       double(instance.hi[2]) + instance.lo[2]};
    const Vec up = unit({instance.up[0], instance.up[1], instance.up[2]});
    const Vec tangent = unit(cross(std::abs(up.z) < .9 ? Vec{0,0,1} : Vec{0,1,0}, up));
    const Vec across = cross(up, tangent);
    const double sine = std::sin(instance.yaw), cosine = std::cos(instance.yaw);
    return {position, {tangent * cosine + across * sine, across * cosine - tangent * sine, up}, instance.scale};
}

EcologyTextures makeEcologyTextures() {
    EcologyTextures result;
    for(unsigned slice=0;slice<result.size();++slice) {
        auto& mips=result[slice];
        mips.push_back({256,ecologyTexture(EcologySurface(slice+1),256)});
        for(unsigned edge=128;edge>=2;edge/=2) {
            std::vector<std::uint8_t> coarse(std::size_t(edge)*edge*4);
            const auto& fine=mips.back().pixels;
            for(unsigned y=0;y<edge;++y) for(unsigned x=0;x<edge;++x) {
                std::array<unsigned,3> color{};
                for (unsigned j=0;j<2;++j) for (unsigned i=0;i<2;++i) {
                    const auto p=(std::size_t(2*y+j)*edge*2+2*x+i)*4;
                    for (unsigned c=0;c<3;++c) color[c]+=fine[p+c];
                }
                const auto p=(std::size_t(y)*edge+x)*4;
                for (unsigned c=0;c<3;++c) coarse[p+c]=std::uint8_t(color[c]/4);
                coarse[p+3]=255;
            }
            mips.push_back({edge,std::move(coarse)});
        }
    }
    return result;
}

} // namespace voxel
