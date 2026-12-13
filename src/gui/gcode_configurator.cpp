#include "gcode_configurator.hpp"
#include "gl_view.hpp"
#include "theme.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QFontDatabase>
#include <QMessageBox>
#include <QUrl>
#include <QFormLayout>
#include <QFutureWatcher>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QSet>
#include <limits>
#include <QSpinBox>
#include <QSplitter>
#include <QSyntaxHighlighter>
#include <QTabWidget>
#include <QTextBlock>
#include <QTimer>
#include <QVBoxLayout>
#include <QtConcurrentRun>

namespace pathrefine {
namespace {
constexpr int page_size=250;

QLabel* caption(const QString& text) {
    auto* label=new QLabel(text);
    label->setProperty("caption",true);
    return label;
}

QPushButton* button(const QString& name,const QString& text) {
    auto* widget=new QPushButton(text);
    widget->setObjectName(name);
    widget->setAutoDefault(false);
    widget->setCursor(Qt::PointingHandCursor);
    return widget;
}

QPlainTextEdit* code_view(const QString& name) {
    auto* code=new QPlainTextEdit;
    code->setObjectName(name);
    code->setReadOnly(true);
    code->setLineWrapMode(QPlainTextEdit::NoWrap);
    code->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    code->setMinimumSize(140,72);
    return code;
}

class SourceColors final : public QSyntaxHighlighter {
public:
    using QSyntaxHighlighter::QSyntaxHighlighter;
    std::shared_ptr<const SourceProgram> program;
    int first=0;
protected:
    void highlightBlock(const QString& row) override {
        const int index=first+currentBlock().blockNumber();
        if (!program || index>=int(program->lines.size())) { return; }
        const int offset=int(row.indexOf('\t'))+1;
        setFormat(0,offset,program->lines[index].excluded ? QColor("#ff996d") : QColor("#77879b"));
        const auto text=QStringView(row).sliced(offset);
        for (auto m : mark_fields(text,program->profile)) {
            const auto color=m.role<8 ? "#c1f56a" : m.role<11 ? "#82c6ff" : "#ffd486";
            setFormat(offset+m.start,m.length,QColor(color));
        }
    }
};

QFormLayout* form_tab(QTabWidget* tabs,const QString& title) {
    auto* content=new QWidget;
    auto* form=new QFormLayout(content);
    form->setRowWrapPolicy(QFormLayout::DontWrapRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setVerticalSpacing(9);
    form->setContentsMargins(12,14,12,14);
    auto* scroll=new QScrollArea;
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    scroll->setWidget(content);
    tabs->addTab(scroll,title);
    return form;
}

struct Preview {
    ParseResult parsed;
    QString sample,error;
};

void show_path(GlView& view,const Toolpath& path,Scene scene) {
    view.set_scene(std::move(scene));
    view.camera.fit(path,true,view.size());
    view.camera.isometric(view.size());
    view.update();
}

} // namespace

struct GcodeConfigurator::Editor final : QObject {
    GcodeConfigurator& dialog;
    std::shared_ptr<const SourceProgram> program;
    std::vector<GcodeProfile> all;
    int index=0,first=0;
    bool awaiting_path=false;
    bool loading=true,applied=false,dirty=false,running=false;
    QComboBox *profiles=new QComboBox,*role=new QComboBox;
    QLineEdit *name=new QLineEdit,*order,*separator,*decimal,*comment,*clearance,*plunge;
    QSpinBox *precision=new QSpinBox,*step=new QSpinBox,*line=new QSpinBox;
    QCheckBox *parentheses,*modal,*omit,*plus,*incremental,*inches,*checksum;
    QPlainTextEdit *prefixes,*resets,*markers;
    std::array<QLineEdit*,3> material{};
    std::array<QLineEdit*,8> commands{};
    std::array<QLineEdit*,7> fields{};
    std::array<QLineEdit*,5> scale{};
    QPushButton *remove=button("removeProfile","Delete"),*save=button("saveProfiles","Save profiles");
    QPushButton *apply=button("applyProfile","Apply"),*assign=button("assignField","Assign");
    QLabel *status=new QLabel,*total=new QLabel,*notice=nullptr;
    QTabWidget *preview=new QTabWidget,*rules=new QTabWidget;
    QPlainTextEdit *source=code_view("programSource"),*sample=code_view("outputSample");
    SourceColors* colors=new SourceColors(source->document());
    QListWidget* diagnostics=new QListWidget;
    QPushButton *copy=button("copyProfile","Copy"),*rename=button("renameProfile","Rename");
    QTimer debounce;
    QFutureWatcher<Preview> watcher;
    ParseResult parsed;

    Editor(GcodeConfigurator& owner,std::shared_ptr<const SourceProgram> input,
           const ProfileCatalog& catalog,const QString& reason)
        : dialog(owner),program(std::move(input)),all(catalog.profiles) {
        awaiting_path=all.empty() || (program && program->spans.empty());
        if (program) {
            const auto it=std::find_if(all.begin(),all.end(),[&](const auto& p) { return p.name==program->profile.name; });
            if (it!=all.end()) { index=int(it-all.begin()); }
            else if (!all.empty() && reason.isEmpty()) {
                notice=new QLabel("The current profile is no longer available. Apply a profile to reinterpret the open program.");
            }
        }
        auto* root=new QVBoxLayout(&dialog);
        root->setContentsMargins(18,16,18,16);
        root->setSpacing(12);
        auto* header=new QHBoxLayout;
        profiles->setObjectName("profiles");
        profiles->setMinimumWidth(210);
        header->addWidget(caption("PROFILES"));
        header->addWidget(profiles,1);
        auto* create=button("newProfile","New");
        auto* folder=button("openProfilesFolder","Open profiles folder");
        header->addWidget(create);
        header->addWidget(copy);
        header->addWidget(rename);
        header->addWidget(remove);
        header->addWidget(folder);
        folder->setToolTip(catalog.directory);
        connect(folder,&QPushButton::clicked,this,[this,path=catalog.directory] {
            if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) { status->setText("Cannot open "+path); }
        });
        root->addLayout(header);
        if (!catalog.warnings.isEmpty()) {
            auto* warning=new QLabel(catalog.warnings.join('\n'));
            warning->setTextFormat(Qt::PlainText);
            warning->setWordWrap(true);
            root->addWidget(warning);
        }
        if (!reason.isEmpty()) { notice=new QLabel(reason); }
        if (notice) {
            notice->setStyleSheet("color:#ffc477;");
            notice->setWordWrap(true);
            root->addWidget(notice);
        }
        root->addWidget(divider());
        auto* body=new QSplitter;
        body->setChildrenCollapsible(false);
        body->setHandleWidth(14);
        root->addWidget(body,1);
        auto* data=new QSplitter(Qt::Vertical);
        data->setChildrenCollapsible(false);
        data->setHandleWidth(10);
        body->addWidget(data);
        build_source(data);
        build_preview(data);
        data->setSizes({410,168});
        auto* right=new QWidget;
        auto* right_layout=new QVBoxLayout(right);
        right_layout->setContentsMargins(0,0,0,0);
        auto* title=new QHBoxLayout;
        title->addWidget(caption("RULES"));
        name->setObjectName("profileName");
        title->addWidget(name,1);
        right_layout->addLayout(title);
        right_layout->addWidget(rules);
        right->setMinimumWidth(332);
        body->addWidget(right);
        body->setSizes({760,355});
        build_rules();
        auto* footer=new QHBoxLayout;
        status->setWordWrap(true);
        status->setTextFormat(Qt::PlainText);
        status->setObjectName("profileStatus");
        status->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        footer->addWidget(status,1);
        auto* cancel=button("cancelProfile","Cancel");
        footer->addWidget(cancel);
        footer->addWidget(save);
        footer->addWidget(apply);
        apply->setProperty("primary",true);
        apply->setVisible(bool(program));
        if (!program) { save->setProperty("primary",true); }
        root->addLayout(footer);
        connect(cancel,&QPushButton::clicked,&dialog,&QDialog::reject);
        connect(save,&QPushButton::clicked,this,[this] { applied=false; dialog.accept(); });
        connect(apply,&QPushButton::clicked,this,[this] { applied=true; dialog.accept(); });
        connect(profiles,&QComboBox::currentIndexChanged,this,[this](int selected) {
            if (!loading && selected>=0) { choose(selected); }
        });
        connect(create,&QPushButton::clicked,this,[this] {
            try { add(starter_profiles().front(),"New profile"); }
            catch (const std::exception& e) { status->setText(QString::fromUtf8(e.what())); }
        });
        connect(rename,&QPushButton::clicked,this,[this] { name->setFocus(); name->selectAll(); });
        connect(copy,&QPushButton::clicked,this,[this] { add(all[index],all[index].name+" copy"); });
        connect(remove,&QPushButton::clicked,this,[this] {
            if (QMessageBox::question(&dialog,"Delete profile",QString("Delete “%1” when you save or apply changes?")
                    .arg(all[index].name),QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel)!=QMessageBox::Yes) { return; }
            all.erase(all.begin()+index);
            choose(std::min(index,int(all.size())-1));
        });
        connect(name,&QLineEdit::textChanged,this,[this] { changed(); });
        connect(precision,&QSpinBox::valueChanged,this,[this] { changed(); });
        connect(step,&QSpinBox::valueChanged,this,[this] { changed(); });
        debounce.setSingleShot(true);
        debounce.setInterval(180);
        connect(&debounce,&QTimer::timeout,this,[this] { analyze(); });
        connect(&watcher,&QFutureWatcher<Preview>::finished,this,[this] { ready(); });
        choose(all.empty() ? -1 : index);
        page(0);
    }

    void build_source(QSplitter* parent) {
        auto* panel=new QWidget;
        auto* column=new QVBoxLayout(panel);
        column->setContentsMargins(0,0,0,0);
        auto* tools=new QHBoxLayout;
        tools->addWidget(caption("SOURCE"));
        tools->addStretch();
        auto* prev=button("previousPage","‹");
        auto* next=button("nextPage","›");
        prev->setToolTip("Previous 250 lines");
        next->setToolTip("Next 250 lines");
        tools->addWidget(prev);
        tools->addWidget(next);
        line->setObjectName("sourceLine");
        line->setRange(1,program ? int(program->lines.size()) : 1);
        line->setKeyboardTracking(false);
        line->setButtonSymbols(QAbstractSpinBox::NoButtons);
        line->setPrefix("Line ");
        tools->addWidget(line);
        tools->addWidget(total);
        total->setProperty("muted",true);
        column->addLayout(tools);
        source->setPlaceholderText("Open a G-code file to assign fields from examples.");
        column->addWidget(source,1);
        auto* teach=new QHBoxLayout;
        teach->addWidget(caption("SELECTION"));
        role->addItems(command_names()+field_names());
        role->setObjectName("assignmentRole");
        role->setCurrentIndex(1);
        teach->addWidget(role,1);
        teach->addWidget(assign);
        assign->setToolTip("Select a command or value in the source and assign its meaning.");
        column->addLayout(teach);
        parent->addWidget(panel);
        connect(prev,&QPushButton::clicked,this,[this] { line->setValue(std::max(1,first-page_size+1)); });
        connect(next,&QPushButton::clicked,this,[this] { line->setValue(first+page_size+1); });
        connect(line,&QSpinBox::valueChanged,this,[this](int number) { page(number-1); });
        connect(assign,&QPushButton::clicked,this,[this] { learn(); });
        assign->setEnabled(false);
        connect(source,&QPlainTextEdit::selectionChanged,this,[this] {
            if (index<0) { return; }
            auto cursor=source->textCursor();
            const auto token=cursor.selectedText().trimmed();
            assign->setEnabled(!token.isEmpty() && !token.contains(QChar::ParagraphSeparator));
            if (token.isEmpty()) { return; }
            const auto& profile=all[index];
            for (int j=0;j<7;++j) {
                if (!profile.fields[j].isEmpty() && token.startsWith(profile.fields[j],Qt::CaseInsensitive)) {
                    role->setCurrentIndex(j+8); break;
                }
            }
        });
    }

    void page(int row) {
        if (!program) { return; }
        first=(row/page_size)*page_size;
        total->setText(QString("of %1").arg(program->lines.size()));
        QStringList lines;
        for (int i=first;i<std::min(first+page_size,int(program->lines.size()));++i) {
            lines.append(QString("%1\t").arg(i+1,6)+program->text(i));
        }
        colors->program=index<0 ? nullptr : program;
        colors->first=first;
        source->setPlainText(lines.join('\n'));
        source->setTextCursor(QTextCursor(source->document()->findBlockByNumber(row-first)));
        source->centerCursor();
    }

    void build_preview(QSplitter* parent) {
        preview->addTab(sample,"Output sample");
        diagnostics->setObjectName("profileDiagnostics");
        preview->addTab(diagnostics,"Diagnostics");
        parent->addWidget(preview);
        connect(diagnostics,&QListWidget::itemClicked,this,[this](auto* item) {
            const int n=item->text().section(' ',1,1).toInt();
            if (n>0) { line->setValue(n); }
        });
    }

    QLineEdit* edit(const QString& key,const QString& hint={}) {
        auto* input=new QLineEdit;
        input->setObjectName(key);
        input->setPlaceholderText(hint);
        input->setMinimumWidth(44);
        connect(input,&QLineEdit::textChanged,this,[this] { changed(); });
        return input;
    }

    QCheckBox* option(QFormLayout* form,const QString& title) {
        auto* box=new QCheckBox(title);
        form->addRow(box);
        connect(box,&QCheckBox::toggled,this,[this] { changed(); });
        return box;
    }

    void build_rules() {
        auto* moves=form_tab(rules,"Motion");
        const auto titles=command_names();
        for (int j=0;j<8;++j) {
            commands[j]=edit("command"+QString::number(j),j==2 ? "Vertical entry" : j==3 ? "Rapid" : "Optional");
            moves->addRow(titles[j],commands[j]);
        }
        modal=option(moves,"Allow modal motion");
        omit=option(moves,"Omit unchanged axes on output");
        incremental=option(moves,"Start in incremental mode");
        inches=option(moves,"Start in inches");


        auto* words=form_tab(rules,"Fields");
        auto* help=new QLabel("Use labels such as X or U=, or @1, @2… for numeric columns. Negative scales reverse axes.");
        help->setWordWrap(true);
        help->setProperty("muted",true);
        words->addRow(help);
        const auto labels=field_names();
        for (int j=0;j<7;++j) {
            auto* row=new QHBoxLayout;
            fields[j]=edit("field"+QString::number(j),"Label");
            row->addWidget(fields[j]);
            if (j<5) {
                row->addWidget(new QLabel("×"));
                scale[j]=edit("scale"+QString::number(j),"Scale");
                row->addWidget(scale[j]);
            }
            words->addRow(labels[j],row);
        }
        words->addRow("Output order",order=edit("fieldOrder","XYZF"));
        words->addRow("Separator",separator=edit("separator","Compact"));
        separator->setToolTip("Use Space, Tab, a literal separator or an empty field for compact words.");
        words->addRow("Decimal mark",decimal=edit("decimal",". or ,"));
        words->addRow("Line comment",comment=edit("lineComment","Disabled"));
        parentheses=option(words,"Parenthesized comments");
        auto* headers=form_tab(rules,"Headers");
        auto* info=new QLabel("Use one literal per line. A recognition marker confirms the detected format. Leave the list empty to require no markers.");
        info->setWordWrap(true);
        info->setProperty("muted",true);
        headers->addRow(info);
        const auto literals=[&](const QString& key,const QString& title) {
            auto* values=new QPlainTextEdit;
            values->setObjectName(key);
            values->setFixedHeight(72);
            values->setLineWrapMode(QPlainTextEdit::NoWrap);
            connect(values,&QPlainTextEdit::textChanged,this,[this] { changed(); });
            headers->addRow(title,values);
            return values;
        };
        markers=literals("markers","Recognition markers");
        prefixes=literals("prefixes","Header prefixes");
        resets=literals("resetLines","Position reset lines");
        for (int j=0;j<3;++j) {
            material[j]=edit("material"+QString::number(j),"Prefix");
            headers->addRow("Material "+QString("XYZ").mid(j,1),material[j]);
        }
        auto* output=form_tab(rules,"Output");
        precision->setRange(-1,12);
        precision->setSpecialValueText("Automatic");
        precision->setObjectName("precision");
        output->addRow("Decimal places",precision);
        plus=option(output,"Write explicit positive signs");
        step->setRange(0,1000000000);
        step->setSpecialValueText("Automatic");
        step->setToolTip("Automatic uses available numbers within a regularly numbered block, including decimal rollovers to zero.");
        step->setObjectName("numberStep");
        output->addRow("Number step",step);
        checksum=option(output,"Recalculate XOR checksums (*)");
        output->addRow(divider());
        output->addRow(caption("TRAVEL AFTER DELETION"));
        output->addRow("Clearance Z (mm)",clearance=edit("clearanceZ","Required"));
        output->addRow("Plunge feed",plunge=edit("plungeFeed","From source"));
        auto* hint=new QLabel("Travel lifts to the specified Z, moves across, then plunges to the next point. Review every added move before saving.");
        hint->setWordWrap(true);
        hint->setProperty("muted",true);
        output->addRow(hint);
    }

    void add(GcodeProfile p,QString base) {
        p.name=base;
        for (int n=2;std::any_of(all.begin(),all.end(),[&](const auto& a) { return a.name.compare(p.name,Qt::CaseInsensitive)==0; });++n) {
            p.name=base+" "+QString::number(n);
        }
        all.push_back(std::move(p));
        choose(int(all.size()-1));
    }

    void choose(int selected) {
        loading=true;
        index=selected;
        profiles->clear();
        for (const auto& p : all) { profiles->addItem(p.name); }
        profiles->setCurrentIndex(index);
        const bool selected_profile=index>=0;
        for (auto* control : {remove,copy,rename}) { control->setEnabled(selected_profile); }
        name->setEnabled(selected_profile);
        rules->setEnabled(selected_profile);
        profiles->setEnabled(selected_profile);
        assign->setEnabled(selected_profile && source->textCursor().hasSelection());
        if (!selected_profile) {
            name->clear();
            rules->hide();
            sample->clear();
            diagnostics->clear();
            preview->setTabText(1,"Diagnostics");
            colors->program.reset();
            colors->rehighlight();
            parsed={};
            loading=false;
            schedule();
            return;
        }
        rules->show();
        const auto& p=all[index];
        name->setText(p.name);
        name->setToolTip("Profile name");
        for (int j=0;j<8;++j) { commands[j]->setText(p.commands[j]); }
        for (int j=0;j<7;++j) { fields[j]->setText(p.fields[j]); }
        const auto value=[](std::optional<double> n) { return n ? QString::number(*n,'g',15) : QString(); };
        for (int j=0;j<5;++j) { scale[j]->setText(value(p.scale[j])); }
        order->setText(p.order);
        separator->setText(p.separator==" " ? "Space" : p.separator=="\t" ? "Tab" : p.separator);
        decimal->setText(p.decimal);
        comment->setText(p.comment);
        modal->setChecked(p.modal);
        omit->setChecked(p.omit_axes);
        plus->setChecked(p.explicit_plus);
        incremental->setChecked(p.incremental);
        inches->setChecked(p.inches);
        prefixes->setPlainText(p.header_prefixes.join('\n'));
        resets->setPlainText(p.reset_lines.join('\n'));
        markers->setPlainText(p.recognition_markers.join('\n'));
        for (int j=0;j<3;++j) { material[j]->setText(p.material_xyz[j]); }
        parentheses->setChecked(p.parentheses);
        checksum->setChecked(p.xor_checksum);
        step->setValue(p.number_step);
        precision->setValue(p.decimals);
        clearance->setText(value(p.clearance_mm));
        plunge->setText(value(p.plunge_feed));
        loading=false;
        schedule();
    }

    void changed() {
        if (loading || index<0) { return; }
        auto p=all[index];
        p.name=name->text().trimmed();
        for (int j=0;j<8;++j) { p.commands[j]=commands[j]->text().trimmed(); }
        for (int j=0;j<7;++j) { p.fields[j]=fields[j]->text().trimmed(); }
        for (int j=0;j<5;++j) { p.scale[j]=scale[j]->text().toDouble(); }
        p.order=order->text().trimmed().toUpper();
        p.separator=separator->text();
        if (p.separator.compare("Space",Qt::CaseInsensitive)==0) { p.separator=" "; }
        if (p.separator.compare("Tab",Qt::CaseInsensitive)==0) { p.separator="\t"; }
        p.decimal=decimal->text();
        p.comment=comment->text();
        p.modal=modal->isChecked();
        p.omit_axes=omit->isChecked();
        p.explicit_plus=plus->isChecked();
        p.incremental=incremental->isChecked();
        p.inches=inches->isChecked();
        p.header_prefixes=prefixes->toPlainText().split('\n',Qt::SkipEmptyParts);
        p.reset_lines=resets->toPlainText().split('\n',Qt::SkipEmptyParts);
        p.recognition_markers=markers->toPlainText().split('\n',Qt::SkipEmptyParts);
        for (int j=0;j<3;++j) { p.material_xyz[j]=material[j]->text().trimmed(); }
        p.parentheses=parentheses->isChecked();
        p.xor_checksum=checksum->isChecked();
        p.number_step=step->value();
        p.decimals=precision->value();
        const auto optional=[](QLineEdit* widget)->std::optional<double> {
            if (widget->text().trimmed().isEmpty()) { return {}; }
            bool ok=false;
            const auto v=widget->text().toDouble(&ok);
            return ok ? v : std::numeric_limits<double>::quiet_NaN();
        };
        p.clearance_mm=optional(clearance);
        p.plunge_feed=optional(plunge);
        all[index]=p;
        profiles->setItemText(index,p.name.isEmpty() ? "Untitled" : p.name);
        schedule();
    }

    void learn() {
        const auto cursor=source->textCursor();
        const auto text=cursor.block().text().section('\t',1);
        const int offset=cursor.block().text().indexOf('\t')+1;
        const int begin=cursor.selectionStart()-cursor.block().position()-offset;
        const auto selected=cursor.selectedText().mid(std::max(0,-begin));
        auto p=all[index];
        try {
            learn_example(p,text,selected,role->currentIndex(),std::max(0,begin));
            all[index]=p;
            choose(index);
            rules->setCurrentIndex(role->currentIndex()<8 ? 0 : 1);
        } catch (const std::exception& e) { status->setText(QString::fromUtf8(e.what())); }
    }

    void schedule() {
        dirty=true;
        apply->setEnabled(false);
        debounce.stop();
        QSet<QString> names;
        QString error;
        for (int j=0;j<int(all.size());++j) {
            const auto& p=all[j];
            error=p.error();
            if (names.contains(profile_filename(p.name).toCaseFolded())) { error="Choose a unique profile name."; }
            if (!error.isEmpty()) {
                if (j!=index) { error=profiles->itemText(j)+" · "+error; }
                break;
            }
            names.insert(profile_filename(p.name).toCaseFolded());
        }
        save->setEnabled(error.isEmpty());
        if (!error.isEmpty()) { status->setText(error); return; }
        if (index<0) { status->setText("No profiles. Choose New to create one."); return; }
        if (!program) { status->setText(profile_filename(all[index].name)); return; }
        status->setText("Analyzing program…");
        debounce.start();
    }

    void analyze() {
        if (running || index<0) { return; }
        running=true;
        dirty=false;
        watcher.setFuture(QtConcurrent::run([bytes=program->bytes,p=all[index]] {
            Preview output;
            try {
                output.parsed=parse_gcode(bytes,p);
                output.sample=preview_lines(output.parsed).join('\n');
            } catch (const std::exception& e) { output.error=QString::fromUtf8(e.what()); }
            return output;
        }));
    }

    void ready() {
        running=false;
        auto result=watcher.future().takeResult();
        if (dirty) {
            if (index>=0 && save->isEnabled() && !debounce.isActive()) { debounce.start(); }
            return;
        }
        parsed=std::move(result.parsed);
        if (!parsed.program) { status->setText(result.error); return; }
        program=parsed.program;
        if (notice && awaiting_path && !parsed.path.segments.empty()) {
            notice->hide();
        }
        colors->program=program;
        colors->rehighlight();
        diagnostics->clear();
        diagnostics->addItems(program->diagnostics);
        if (!parsed.ambiguity.isEmpty()) { diagnostics->addItem(parsed.ambiguity); }
        if (!result.error.isEmpty()) { diagnostics->addItem(result.error); }
        preview->setTabText(1,QString("Diagnostics (%1)").arg(diagnostics->count()));
        sample->setPlainText(result.error.isEmpty() ? result.sample : result.error);
        apply->setEnabled(!parsed.path.segments.empty());
        status->setText(parsed.path.segments.empty() ? parsed.ambiguity :
            QString("%1 "+QString(parsed.path.segments.size()==1 ? "path" : "paths")+"   ·   %2 points   ·   %3 excluded lines")
            .arg(parsed.path.segments.size()).arg(path_metrics(parsed.path).points).arg(program->excluded));
    }
};

GcodeConfigurator::GcodeConfigurator(QWidget* parent,std::shared_ptr<const SourceProgram> program,
                                   const ProfileCatalog& catalog,const QString& reason)
    : QDialog(parent) {
    setObjectName("gcodeConfigurator");
    setWindowTitle("G-code Configurator");
    setWindowFlag(Qt::WindowMaximizeButtonHint);
    setStyleSheet(R"css(
        QTabWidget::pane {border:1px solid palette(mid);border-radius:5px;}
        QTabBar::tab {padding:9px 14px;color:#a6b5c5;border-bottom:2px solid transparent;}
        QTabBar::tab:selected {color:palette(highlight);border-color:palette(highlight);}
        QTabBar::tab:hover {background:palette(alternate-base);}
        QPlainTextEdit,QListWidget {background:palette(base);border:1px solid palette(mid);border-radius:5px;padding:8px;}
        QListWidget::item {padding:5px;}
        QScrollArea {border:0;}
    )css");
    editor_=std::make_unique<Editor>(*this,std::move(program),catalog,reason);
    resize(QSize(1180,754).boundedTo(screen()->availableSize()-QSize(40,70)));
}

GcodeConfigurator::~GcodeConfigurator()=default;
bool GcodeConfigurator::applied() const { return editor_->applied; }
const ParseResult& GcodeConfigurator::program() const { return editor_->parsed; }
std::vector<GcodeProfile> GcodeConfigurator::profiles() const {
    return editor_->all;
}

bool confirm_travel(QWidget& parent,const ProgramExport& output) {
    QDialog dialog(&parent);
    dialog.setObjectName("reviewTravel");
    dialog.setWindowTitle("Review new travel moves");
    auto* layout=new QVBoxLayout(&dialog);
    auto* title=new QLabel(QString("%1 new travel paths").arg(output.travel.segments.size()));
    title->setProperty("title",true);
    layout->addWidget(title);
    layout->addWidget(new QLabel("Check clearance, directions and feed rates before saving. No collision check is performed."));
    auto* split=new QSplitter;
    auto* view=new GlView(0);
    view->set_editing_enabled(false);
    split->addWidget(view);
    auto* code=code_view("travelCode");
    code->setPlainText(output.travel_code.join('\n'));
    split->addWidget(code);
    split->setSizes({530,370});
    layout->addWidget(split,1);
    auto* footer=new QHBoxLayout;
    auto* cancel=button("cancelTravel","Cancel");
    auto* accept=button("confirmTravel","Confirm and save");
    accept->setProperty("primary",true);
    footer->addStretch();
    footer->addWidget(cancel);
    footer->addWidget(accept);
    layout->addLayout(footer);
    QObject::connect(cancel,&QPushButton::clicked,&dialog,&QDialog::reject);
    QObject::connect(accept,&QPushButton::clicked,&dialog,&QDialog::accept);
    dialog.resize(QSize(960,570).boundedTo(dialog.screen()->availableSize()-QSize(40,70)));
    show_path(*view,output.travel,build_scene(output.travel,{},UiConfig{},{}));
    cancel->setFocus();
    return dialog.exec()==QDialog::Accepted;
}
} // namespace pathrefine
