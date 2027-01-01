#pragma once
#include <QDialog>
#include <QDockWidget>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QTabWidget>
#include <QTabBar>
#include <QTextBrowser>
#include <QToolButton>
#include <QVBoxLayout>
#include <array>

class MatchSummary : public QPushButton {
    std::array<QLabel*,4> keys{},values{};
public:
    explicit MatchSummary(QWidget* parent):QPushButton(parent) {
        setObjectName("matchSummary");
        setAccessibleName(tr("匹配结果与数据概况"));
        setCursor(Qt::PointingHandCursor);
        auto grid=new QGridLayout(this);
        grid->setContentsMargins(8,2,8,2);
        grid->setHorizontalSpacing(12);
        grid->setVerticalSpacing(0);
        QStringList labels{"匹配结果 ▾","RMSE (mm)","P95 (mm)","法向一致性"};
        for(int i=0;i<4;++i) {
            keys[i]=new QLabel(labels[i]);
            values[i]=new QLabel("—");
            keys[i]->setStyleSheet("color:#A1A1AA; font-size:8pt;");
            for(auto label:{keys[i],values[i]}) {
                label->setAttribute(Qt::WA_TransparentForMouseEvents);
                label->setAlignment(Qt::AlignCenter);
                label->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
            }
            grid->addWidget(keys[i],0,i);
            grid->addWidget(values[i],1,i);
            grid->setColumnStretch(i,1);
        }
        setSizePolicy(QSizePolicy::Preferred,QSizePolicy::Expanding);
        setMinimumWidth(100);
        setFlat(true);
    }
    QSize sizeHint() const override { return {404,46}; }
    QSize minimumSizeHint() const override { return {100,42}; }
    void resizeEvent(QResizeEvent* event) override {
        QPushButton::resizeEvent(event);
        const bool expanded=width()>=348;
        for(int i=1;i<4;++i) {
            keys[i]->setVisible(expanded);
            values[i]->setVisible(expanded);
            static_cast<QGridLayout*>(layout())->setColumnStretch(i,expanded?1:0);
        }
    }
    void showValues(QString verdict,QString rmse,QString p95,QString normal,QString coverage,QString tone) {
        QStringList data{verdict,rmse,p95,normal};
        for(int i=0;i<4;++i) values[i]->setText(data[i]);
        auto color=tone=="pass"?"#2AC44E":tone=="warn"?"#F57C00":tone=="fail"?"#E53935":"#A1A1AA";
        values[0]->setStyleSheet(QString("color:%1;font-weight:600").arg(color));
        setToolTip(tr("%1　%2\nRMSE %3 mm　P95 %4 mm　法向一致性 %5\n点击查看完整数据")
            .arg(verdict,coverage,rmse,p95,normal));
    }
};

class OperationPages : public QTabWidget {
public:
    explicit OperationPages(QWidget* parent):QTabWidget(parent) {
        setObjectName("operationPages");
        setDocumentMode(true);
        tabBar()->setExpanding(true);
        tabBar()->setUsesScrollButtons(false);
        setStyleSheet(
            "QTabWidget#operationPages QTabBar::tab { padding:7px 6px; }"
            "QTabWidget#operationPages QPushButton { padding:5px 6px; }"
            "QTabWidget#operationPages QScrollArea { border:none; }"
            "QTabWidget#operationPages QDoubleSpinBox { min-height:21px; }");
    }
    int addPage(QString name,QVBoxLayout*& panel) {
        auto scroll=new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto page=new QWidget;
        panel=new QVBoxLayout(page);
        panel->setAlignment(Qt::AlignTop);
        panel->setSpacing(7);
        panel->setContentsMargins(9,10,9,10);
        panel->setSizeConstraint(QLayout::SetMinimumSize);
        scroll->setWidget(page);
        return addTab(scroll,name);
    }
};
