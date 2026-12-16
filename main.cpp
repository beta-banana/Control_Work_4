#include <QtWidgets>
#include <QtNetwork>
#include <cmath>
struct Packet { quint16 seq; quint8 id; qint32 lat,lon,alt; float gyro,accel; };
quint16 crc(const QByteArray &b){quint16 c=0xffff;for(auto a:b){c^=quint16(quint8(a))<<8;for(int i=0;i<8;i++)c=c&0x8000?quint16((c<<1)^0x1021):quint16(c<<1);}return c;}
QByteArray pack(const Packet&p){QByteArray b;QDataStream s(&b,QIODevice::WriteOnly);s.setByteOrder(QDataStream::LittleEndian);s.setFloatingPointPrecision(QDataStream::SinglePrecision);s<<quint8(0xfd)<<quint8(1)<<quint8(20)<<p.seq<<p.id<<quint8(1)<<p.lat<<p.lon<<p.alt<<p.gyro<<p.accel;s<<crc(b);return b;}
class PacketParser {public: bool parse(QByteArray b,Packet&p,QString&e){if(b.size()!=29){e="Неверная длина";return false;}QDataStream s(b);s.setByteOrder(QDataStream::LittleEndian);s.setFloatingPointPrecision(QDataStream::SinglePrecision);quint8 magic,ver,len,msg;quint16 sum;s>>magic>>ver>>len>>p.seq>>p.id>>msg>>p.lat>>p.lon>>p.alt>>p.gyro>>p.accel>>sum;if(magic!=0xfd||ver!=1||len!=20||msg!=1){e="Неверный заголовок";return false;}if(sum!=crc(b.left(27))){e=QString("Packet seq=%1: CRC mismatch, rejected").arg(p.seq);return false;}return true;}};
class ComplementaryFilter {double angle=0;bool init=false;public: double update(double g,double a,double dt){if(!init){angle=a;init=true;}else angle=.98*(angle+g*dt)+.02*a;return angle;}};
class TelemetryValidator {struct S{int errors=0;qint64 until=0;bool known=false;double alt=0;};QHash<int,S> sources;public:bool validate(const Packet&p,qint64 now,QString&e){auto&s=sources[p.id];if(now<s.until){e="Источник в карантине";return false;}if(s.until){s.until=0;s.errors=0;s.known=false;}double lat=p.lat/1e7,lon=p.lon/1e7,alt=p.alt/1000.;if(std::abs(lat)>90)e=QString("latitude out of range (%1)").arg(lat);else if(std::abs(lon)>180)e="longitude out of range";else if(alt<0||alt>5000)e="altitude out of range";else if(!std::isfinite(p.gyro)||!std::isfinite(p.accel))e="Invalid angle";else if(s.known&&std::abs(alt-s.alt)>1.5)e=QString("altitude jump %1 m > 1.5 m").arg(std::abs(alt-s.alt));if(!e.isEmpty()){if(++s.errors>=3){s.until=now+10000;e+="; карантин на 10 секунд";}return false;}s.errors=0;s.known=true;s.alt=alt;return true;}};
class Network:public QObject {Q_OBJECT QUdpSocket socket;public:Network(){connect(&socket,&QUdpSocket::readyRead,this,&Network::read);}bool bind(quint16 p){return socket.bind(QHostAddress::LocalHost,p);}void send(QByteArray b,quint16 p){socket.writeDatagram(b,QHostAddress::LocalHost,p);}signals:void received(QByteArray,quint16);private slots:void read(){while(socket.hasPendingDatagrams()){auto d=socket.receiveDatagram();if(d.isValid())emit received(d.data(),d.senderPort());}}};
class TelemetryModel:public QObject {Q_OBJECT public:Packet last{};void update(Packet p,double g,double f){last=p;emit changed(p.alt/1000.,g,f,p.accel);}signals:void changed(double,double,double,double);};
class Simulator:public QObject {Q_OBJECT Network net;QTimer timer;quint16 seq=0;int tick=0,bad=0,jump=0,broken=0,skip=0;double bias=0;bool ack=true;QRandomGenerator rng{12345};public:Simulator(){net.bind(14551);connect(&timer,&QTimer::timeout,this,&Simulator::send);connect(&net,&Network::received,this,&Simulator::receive);timer.start(100);}void corrupt(){broken++;}void invalid(){bad+=3;}void altitudeJump(){jump++;}void skip5(){skip+=5;}void run(bool b){if(b)timer.start(100);else timer.stop();}void setAck(bool b){ack=b;}private slots:void send(){++seq;++tick;bias+=.001;if(skip){--skip;return;}double t=tick*.1,noise=(rng.generateDouble()-.5)*1.4;Packet p{seq,1,bad?1400000000:550000000,370000000,jump?800000:qint32(152000+noise*1000),float(.625*std::cos(t/8)+bias),float(2+5*std::sin(t/8)+(rng.generateDouble()-.5)*4)};if(bad)--bad;if(jump)--jump;auto b=pack(p);if(broken){--broken;b[9]=char(b[9]^1);}net.send(b,14540);}void receive(QByteArray b,quint16){if(b.startsWith("TAKEOFF:")&&ack&&rng.bounded(2)==0)net.send("ACK:"+b.mid(8),14540);}};
class GroundStation:public QObject {Q_OBJECT Network net;PacketParser parser;TelemetryValidator validator;ComplementaryFilter filter;TelemetryModel*model;QTimer timer;QElapsedTimer clock;qint64 last=-1,previous=-1,deadline=0;int received=0,corrupted=0,lost=0,attempt=0;quint16 seq=0;bool known=false;QString mode="Idle",link="Lost";double gyro=0;quint32 commandId=0;QByteArray command;void log(QString s){qDebug().noquote()<<s;emit message(s);}void status(){emit state(mode,link,received,corrupted,lost);}void setLink(QString s){if(link!=s){link=s;log("Связь: "+s);status();}}void transmit(){++attempt;net.send(command,14551);deadline=clock.elapsed()+1000;log(QString("TAKEOFF: попытка %1/3").arg(attempt));}public:GroundStation(TelemetryModel*m):model(m){clock.start();connect(&net,&Network::received,this,&GroundStation::receive);connect(&timer,&QTimer::timeout,this,&GroundStation::check);if(!net.bind(14540))log("Порт 14540 недоступен");timer.start(100);}void arm(){if(link!="Normal"||mode!="Idle"){log("Arm отклонён: требуется Idle и связь Normal");return;}mode="Armed";status();}void takeoff(){if(mode!="Armed"||link!="Normal"||attempt){log("TAKEOFF отклонён: требуется Armed и связь Normal");return;}command="TAKEOFF:"+QByteArray::number(++commandId);transmit();}void fault(){mode="Fault";attempt=0;log("Отказ сенсора: Fault, доступна только посадка");status();}void land(){if(mode=="Fault"||mode=="Takeoff"||mode=="Armed"){mode="Land";attempt=0;status();}else log("Посадка недоступна");}private slots:void receive(QByteArray b,quint16 port){if(port!=14551)return;if(b.startsWith("ACK:")){if(attempt&&b.mid(4)==QByteArray::number(commandId)&&mode=="Armed"&&link=="Normal"){attempt=0;mode="Takeoff";log("COMMAND_ACK: ACCEPTED; Armed -> Takeoff");status();}return;}Packet p{};QString err;if(!parser.parse(b,p,err)){if(err.contains("CRC"))++corrupted;log(err);status();return;}auto now=clock.elapsed();if(known){quint16 d=quint16(p.seq-seq);if(d>1&&d<32768)lost+=d-1;else if(d>=32768)log("Последовательность источника сброшена");}seq=p.seq;known=true;if(!validator.validate(p,now,err)){log("Telemetry rejected: "+err);status();return;}++received;double dt=previous<0?.1:qBound(0.,(now-previous)/1000.,.5);previous=last=now;if(link!="Normal"){setLink("Recovering");setLink("Normal");}gyro+=p.gyro*dt;model->update(p,gyro,filter.update(p.gyro,p.accel,dt));status();}void check(){auto now=clock.elapsed();if(last<0||now-last>=3000)setLink("Lost");else if(now-last>=1000)setLink("Degraded");if(attempt&&now>=deadline){if(attempt<3&&link=="Normal")transmit();else{log("Подтверждение не получено: команда отменена");attempt=0;}}}signals:void message(QString);void state(QString,QString,int,int,int);};
class Plot : public QWidget {
    QVector<double> gyro, filtered, accel;
public:
    Plot() { setMinimumHeight(190); setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding); }
    void add(double g, double f, double a) {
        gyro << g; filtered << f; accel << a;
        if (gyro.size() > 200) { gyro.removeFirst(); filtered.removeFirst(); accel.removeFirst(); }
        update();
    }
protected:
    void paintEvent(QPaintEvent *) override {
        QPainter p(this); p.setRenderHint(QPainter::Antialiasing);
        QRectF area = rect().adjusted(48, 12, -16, -28);
        double low=-5, high=5;
        for (const auto &series : {gyro, filtered, accel}) for (double v : series) { low=qMin(low,v); high=qMax(high,v); }
        double margin=(high-low)*.12; low-=margin; high+=margin;
        p.setFont(QFont("Menlo", 9));
        for(int i=0;i<=4;++i) {
            double y=area.top()+area.height()*i/4;
            p.setPen(QColor("#2b4052")); p.drawLine(QPointF(area.left(),y),QPointF(area.right(),y));
            p.setPen(QColor("#91a7b5")); p.drawText(QRectF(0,y-8,40,16),Qt::AlignRight|Qt::AlignVCenter,QString::number(high-(high-low)*i/4,'f',0));
        }
        p.setPen(QColor("#8096a6")); p.drawText(QRectF(area.left(),height()-20,area.width(),16),Qt::AlignRight,"последние 20 с");
        auto draw=[&](const QVector<double>& v, QColor color, double width) {
            QPainterPath path; for(int i=0;i<v.size();++i) {
                QPointF pt(area.left()+i*area.width()/199.,area.top()+(high-v[i])*area.height()/(high-low));
                if(i==0) path.moveTo(pt); else path.lineTo(pt);
            } p.setPen(QPen(color,width)); p.drawPath(path);
        };
        draw(accel,QColor("#d28b6e"),1.1); draw(gyro,QColor("#77a4d5"),1.3); draw(filtered,QColor("#79d7c6"),2.3);
    }
};
class Attitude : public QWidget {
    double angle=0; bool valid=false;
public:
    Attitude(){setMinimumSize(220,180);setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);}
    void setAngle(double a){angle=a;valid=true;update();}
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);p.setRenderHint(QPainter::Antialiasing);QPointF c(width()/2.,height()/2.);double r=qMin(width()*.36,height()*.42);
        p.setPen(QPen(QColor("#486072"),1));p.setBrush(QColor("#122838"));p.drawEllipse(c,r,r);
        p.save(); QPainterPath clip;clip.addEllipse(c,r-4,r-4);p.setClipPath(clip);p.translate(c);p.rotate(-qBound(-80.,angle,80.));
        p.fillRect(QRectF(-r*2,-r*2,r*4,r*2),QColor("#294f6b"));p.fillRect(QRectF(-r*2,0,r*4,r*2),QColor("#725c50"));
        p.setPen(QPen(QColor("#d6e5e9"),2));p.drawLine(QPointF(-r*2,0),QPointF(r*2,0));
        p.setPen(QPen(QColor("#cadde4"),1));for(int i=-2;i<=2;++i)if(i){double y=i*r*.25;p.drawLine(QPointF(-14,y),QPointF(14,y));}p.restore();
        p.setPen(QPen(QColor("#f4cf8a"),3));p.drawLine(QPointF(c.x()-r*.58,c.y()),QPointF(c.x()-12,c.y()));p.drawLine(QPointF(c.x()+12,c.y()),QPointF(c.x()+r*.58,c.y()));p.drawEllipse(c,3,3);
        p.setPen(QColor("#c5d5dc"));p.setFont(QFont("Arial",10));p.drawText(QRectF(0,height()-23,width(),18),Qt::AlignCenter,valid?QString("Крен %1°").arg(angle,0,'f',1):"Нет данных");
    }
};
static QLabel *label(const QString &text,const char *name=nullptr){auto *l=new QLabel(text);if(name)l->setObjectName(name);return l;}
static QFrame *panel(){auto *f=new QFrame;f->setObjectName("panel");return f;}
static QVBoxLayout *panelLayout(QFrame *f,const QString &title,const QString &subtitle=QString()){
    auto *l=new QVBoxLayout(f);l->setContentsMargins(18,16,18,16);l->setSpacing(8);l->addWidget(label(title,"panelTitle"));
    if(!subtitle.isEmpty())l->addWidget(label(subtitle,"muted"));return l;
}
static QLabel *metric(QGridLayout *grid,int row,int col,const QString &name){
    auto *cell=new QWidget;auto *box=new QVBoxLayout(cell);box->setContentsMargins(0,0,8,2);box->setSpacing(3);
    box->addWidget(label(name,"muted"));auto *value=label("—","metric");box->addWidget(value);grid->addWidget(cell,row,col);return value;
}
int main(int argc,char**argv){QApplication app(argc,argv);if(app.arguments().contains("--self-test")){Packet p{65535,1,550000000,370000000,152000,0,2},out{};PacketParser parser;QString e;auto b=pack(p);if(!parser.parse(b,out,e)||out.seq!=65535)return 1;b[9]=char(b[9]^1);e.clear();if(parser.parse(b,out,e)||!e.contains("CRC"))return 2;TelemetryValidator v;e.clear();if(!v.validate(p,0,e))return 3;p.alt=800000;e.clear();if(v.validate(p,100,e))return 4;p.alt=152000;p.lat=1400000000;for(int i=0;i<2;i++){e.clear();if(v.validate(p,200+i,e))return 5;}p.lat=550000000;e.clear();if(v.validate(p,300,e)||!e.contains("карантине"))return 6;e.clear();if(!v.validate(p,10300,e))return 7;ComplementaryFilter f;double x=0;for(int i=0;i<1000;i++)x=f.update(1,2,.1);if(std::abs(x-2)>5)return 8;qInfo()<<"Self-test passed";return 0;}QWidget w; w.setWindowTitle("Пункт управления БПЛА — вариант 2"); w.setMinimumSize(980,700);
app.setStyle("Fusion"); app.setFont(QFont("Arial", 11));
app.setStyleSheet(R"(
 QWidget { background:#0d1d2b; color:#e7f0f3; font-size:12px; }
 QFrame#panel { background:#162b3b; border:1px solid #2c4353; border-radius:8px; }
 QFrame#panel QWidget { background:transparent; }
 QLabel#title { font-size:21px; font-weight:700; color:#f3f8fa; }
 QLabel#panelTitle { font-size:15px; font-weight:700; color:#edf5f7; }
 QLabel#muted { color:#9bb0bd; font-size:11px; }
 QLabel#metric { font-size:23px; font-weight:700; color:#f4f8fa; }
 QLabel#pill { background:#243c4c; border-radius:5px; padding:7px 10px; font-weight:700; }
 QPushButton { background:#294456; border:1px solid #3e5b6d; border-radius:5px; padding:9px 10px; color:#ecf4f6; font-weight:600; text-align:center; }
 QPushButton:hover { background:#37586a; } QPushButton:pressed { background:#203b4c; }
 QPushButton:focus { border:2px solid #8ad8cd; }
 QPushButton#primary { background:#267d78; border-color:#4aada2; color:white; }
 QPushButton#primary:hover { background:#30958c; }
 QPushButton#danger { color:#ffcfbf; border-color:#80554c; background:#493b3b; }
 QPlainTextEdit { background:#102331; border:1px solid #31495a; border-radius:5px; color:#c3d3db; padding:7px; selection-background-color:#376476; }
 QCheckBox { color:#d5e4e9; spacing:8px; padding:3px; }
 QCheckBox::indicator { width:15px; height:15px; border:1px solid #6e8998; border-radius:3px; background:#132838; }
 QCheckBox::indicator:checked { background:#52b5a8; border-color:#7ed2c7; }
 QScrollArea { border:none; background:transparent; }
 QScrollBar:vertical { background:#142b3a; width:8px; } QScrollBar::handle:vertical { background:#4d6879; border-radius:4px; min-height:20px; }
)");
auto *root=new QVBoxLayout(&w);root->setContentsMargins(22,18,22,18);root->setSpacing(13);
auto *head=new QHBoxLayout;auto *brand=new QVBoxLayout;brand->setSpacing(2);brand->addWidget(label("Пункт управления БПЛА","title"));brand->addWidget(label("Наземная станция  /  учебный стенд", "muted"));head->addLayout(brand);head->addStretch();auto *modeBadge=label("Режим: Idle","pill");auto *linkBadge=label("Связь: Lost","pill");head->addWidget(modeBadge);head->addWidget(linkBadge);root->addLayout(head);
auto *body=new QHBoxLayout;body->setSpacing(13);root->addLayout(body,1);
// Left column: flight data and link counters.
auto *left=new QVBoxLayout;left->setSpacing(13);body->addLayout(left,3);
auto *flight=panel();auto *flightLayout=panelLayout(flight,"Параметры полёта","Последняя проверенная телеметрия");auto *grid=new QGridLayout;grid->setHorizontalSpacing(18);grid->setVerticalSpacing(18);auto *altitude=metric(grid,0,0,"Высота, м");auto *roll=metric(grid,0,1,"Крен, °");auto *latitude=metric(grid,1,0,"Широта, °");auto *longitude=metric(grid,1,1,"Долгота, °");flightLayout->addSpacing(8);flightLayout->addLayout(grid);flightLayout->addStretch();left->addWidget(flight,3);
auto *connection=panel();auto *connectionLayout=panelLayout(connection,"Канал телеметрии","UDP  •  источник 1");auto *counters=new QGridLayout;counters->setVerticalSpacing(12);auto *received=metric(counters,0,0,"Принято");auto *corrupted=metric(counters,0,1,"Ошибки CRC");auto *lost=metric(counters,1,0,"Пропущено");auto *sequence=metric(counters,1,1,"Последний seq");connectionLayout->addSpacing(8);connectionLayout->addLayout(counters);connectionLayout->addStretch();left->addWidget(connection,3);
// Centre column: attitude, roll plot and event log.
auto *center=new QVBoxLayout;center->setSpacing(13);body->addLayout(center,6);
auto *instruments=panel();auto *instLayout=panelLayout(instruments,"Ориентация аппарата","Расчёт крена по гироскопу и акселерометру");auto *instRow=new QHBoxLayout;auto *attitude=new Attitude;instRow->addWidget(attitude,3);auto *instDetails=new QVBoxLayout;instDetails->addStretch();instDetails->addWidget(label("Комплементарный фильтр","muted"));auto *filteredValue=label("—","metric");instDetails->addWidget(filteredValue);instDetails->addSpacing(12);instDetails->addWidget(label("Оценка гироскопа","muted"));auto *gyroValue=label("—","metric");instDetails->addWidget(gyroValue);instDetails->addStretch();instRow->addLayout(instDetails,2);instLayout->addLayout(instRow,1);center->addWidget(instruments,3);
auto *chart=panel();auto *chartLayout=panelLayout(chart,"История крена","°  •  последние 200 измерений");auto *plot=new Plot;chartLayout->addWidget(plot,1);auto *legend=label("<span style='color:#79d7c6'>●</span>  фильтр       <span style='color:#77a4d5'>●</span>  гироскоп       <span style='color:#d28b6e'>●</span>  акселерометр","muted");legend->setStyleSheet("color:#b4c7cf;");chartLayout->addWidget(legend);center->addWidget(chart,4);
auto *events=panel();auto *eventsLayout=panelLayout(events,"Журнал событий");auto *log=new QPlainTextEdit;log->setReadOnly(true);log->setMaximumBlockCount(400);log->setPlaceholderText("Здесь появятся события станции");eventsLayout->addWidget(log,1);center->addWidget(events,2);
// Right column: operator controls and simulation tools.
auto *right=new QVBoxLayout;right->setSpacing(13);body->addLayout(right,3);
auto *controls=panel();auto *controlLayout=panelLayout(controls,"Управление полётом","Команды проходят проверку состояния");
TelemetryModel model; GroundStation station(&model); Simulator sim;
auto button=[&](QVBoxLayout *layout,const QString &text,std::function<void()> fn,const char *style=nullptr){auto *b=new QPushButton(text);if(style)b->setObjectName(style);layout->addWidget(b);QObject::connect(b,&QPushButton::clicked,&w,fn);return b;};
button(controlLayout,"Подготовить к взлёту  /  Arm",[&]{station.arm();},"primary");button(controlLayout,"Взлёт",[&]{station.takeoff();});button(controlLayout,"Посадка",[&]{station.land();});controlLayout->addSpacing(4);button(controlLayout,"Отказ сенсора",[&]{station.fault();},"danger");controlLayout->addStretch();right->addWidget(controls,3);
auto *simPanel=panel();auto *simLayout=panelLayout(simPanel,"Учебный эмулятор","Проверка реакции на нештатные ситуации");auto *running=new QCheckBox("Передача телеметрии");running->setChecked(true);simLayout->addWidget(running);QObject::connect(running,&QCheckBox::toggled,&w,[&](bool on){sim.run(on);});auto *ack=new QCheckBox("Ответы ACK  •  50%");ack->setChecked(true);simLayout->addWidget(ack);QObject::connect(ack,&QCheckBox::toggled,&w,[&](bool on){sim.setAck(on);});simLayout->addSpacing(5);button(simLayout,"Повредить пакет",[&]{sim.corrupt();});button(simLayout,"Испортить координаты",[&]{sim.invalid();});button(simLayout,"Прыжок высоты",[&]{sim.altitudeJump();});button(simLayout,"Пропустить 5 пакетов",[&]{sim.skip5();});simLayout->addStretch();right->addWidget(simPanel,4);
QObject::connect(&station,&GroundStation::message,&w,[&](const QString &text){log->appendPlainText(QTime::currentTime().toString("HH:mm:ss")+"   "+text);});
QObject::connect(&station,&GroundStation::state,&w,[&](QString m,QString s,int r,int c,int l){modeBadge->setText("Режим: "+m);linkBadge->setText("Связь: "+s);QString color=s=="Normal"?"#a4e7d6":s=="Degraded"||s=="Recovering"?"#f0ca85":"#f2a59c";linkBadge->setStyleSheet("color:"+color+";");received->setText(QString::number(r));corrupted->setText(QString::number(c));lost->setText(QString::number(l));});
QObject::connect(&model,&TelemetryModel::changed,&w,[&](double alt,double g,double f,double a){altitude->setText(QString::number(alt,'f',1));roll->setText(QString::number(f,'f',1));latitude->setText(QString::number(model.last.lat/1e7,'f',5));longitude->setText(QString::number(model.last.lon/1e7,'f',5));sequence->setText(QString::number(model.last.seq));filteredValue->setText(QString::number(f,'f',1)+"°");gyroValue->setText(QString::number(g,'f',1)+"°");attitude->setAngle(f);plot->add(g,f,a);});
w.resize(1420,900);w.show();return app.exec();}
#include "main.moc"
