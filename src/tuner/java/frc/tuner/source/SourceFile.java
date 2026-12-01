package frc.tuner.source;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import com.github.javaparser.JavaParser;
import com.github.javaparser.JavaToken;
import com.github.javaparser.ParseResult;
import com.github.javaparser.ParserConfiguration;
import com.github.javaparser.Position;
import com.github.javaparser.ast.CompilationUnit;
import com.github.javaparser.ast.Node;
import com.github.javaparser.ast.body.ConstructorDeclaration;
import com.github.javaparser.ast.body.Parameter;
import com.github.javaparser.ast.expr.AnnotationExpr;
import com.github.javaparser.ast.expr.Expression;
import com.github.javaparser.ast.expr.MethodCallExpr;
import com.github.javaparser.ast.expr.NormalAnnotationExpr;
import com.github.javaparser.ast.expr.ObjectCreationExpr;
import com.github.javaparser.ast.expr.SingleMemberAnnotationExpr;
import com.github.javaparser.ast.expr.StringLiteralExpr;

/**
 * One parsed Java file and the tunable-relevant structure found in it. Parsing is done by
 * JavaParser; positions are kept as character offsets into {@link #text} so edits can be spliced
 * into the original text, leaving everything else byte-for-byte the same.
 *
 * <p>
 * Two things are recognised:
 * <ul>
 * <li>Builder chains: {@code new SomeBuilder("name", ...).a(1.0).b(true).finish()}, where the first
 * constructor argument is a string literal. The string is the {@code TunableConstants} name, and
 * each call's method name is a key under it.</li>
 * <li>{@code @TypeStateBuilder} constructors, for the defaults of their {@code @OptionalField}
 * parameters.</li>
 * </ul>
 */
public final class SourceFile {

    /**
     * One {@code .method(args)} call in a chain. If it has exactly one argument, {@code argStart}
     * and {@code argEnd} bound it and {@code literal} is its value (null if not a literal).
     */
    public record Call(String method, int argStart, int argEnd, String argText, Value literal) {
    }

    /**
     * A builder chain. {@code finishOffset} is where the {@code .finish} dot starts, and
     * {@code indent} is the whitespace right before it (copied when inserting calls).
     */
    public record Chain(SourceFile file, String builderType, String name, List<Call> calls,
        int finishOffset, String indent) {

        /** The last call to {@code method}, or null. */
        public Call call(String method) {
            Call found = null;
            for (Call c : calls) {
                if (c.method().equals(method)) {
                    found = c;
                }
            }
            return found;
        }
    }

    /** {@code @OptionalField} defaults for a {@code @TypeStateBuilder} constructor. */
    public record BuilderInfo(String builderType, Map<String, Value> optionalDefaults) {
    }

    /** Thrown when a file can't be parsed. */
    public static class ParseException extends Exception {
        ParseException(String message) {
            super(message);
        }
    }

    public final Path path;
    public final String text;
    public final List<Chain> chains = new ArrayList<>();
    public final List<BuilderInfo> builders = new ArrayList<>();

    /** Start offset of each line (index 0 is line 1). */
    private final List<Integer> lineStarts = new ArrayList<>();

    /** Parse and scan {@code text}. */
    public SourceFile(Path path, String text) throws ParseException {
        this.path = path;
        this.text = text;
        indexLines();

        ParserConfiguration config = new ParserConfiguration()
            .setLanguageLevel(ParserConfiguration.LanguageLevel.JAVA_17)
            // Columns are then plain character counts, matching our offsets.
            .setTabSize(1);
        ParseResult<CompilationUnit> result = new JavaParser(config).parse(text);
        if (!result.isSuccessful() || result.getResult().isEmpty()) {
            throw new ParseException(path + ": " + result.getProblems());
        }
        CompilationUnit cu = result.getResult().get();

        for (ObjectCreationExpr creation : cu.findAll(ObjectCreationExpr.class)) {
            Chain chain = chainFrom(creation);
            if (chain != null) {
                chains.add(chain);
            }
        }
        for (ConstructorDeclaration ctor : cu.findAll(ConstructorDeclaration.class)) {
            ctor.getAnnotationByName("TypeStateBuilder")
                .ifPresent(a -> builders.add(builderFrom(ctor, a)));
        }
    }

    private void indexLines() {
        lineStarts.add(0);
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            if (c == '\r' && i + 1 < text.length() && text.charAt(i + 1) == '\n') {
                i++;
            }
            if (c == '\r' || c == '\n') {
                lineStarts.add(i + 1);
            }
        }
    }

    private int offset(Position p) {
        return lineStarts.get(p.line - 1) + p.column - 1;
    }

    private int startOf(Node n) {
        return offset(n.getRange().orElseThrow().begin);
    }

    private int endOf(Node n) {
        return offset(n.getRange().orElseThrow().end) + 1;
    }

    private Chain chainFrom(ObjectCreationExpr creation) {
        if (creation.getArguments().isEmpty()
            || !(creation.getArgument(0) instanceof StringLiteralExpr name)) {
            return null;
        }
        List<Call> calls = new ArrayList<>();
        Node node = creation;
        while (node.getParentNode().orElse(null) instanceof MethodCallExpr m
            && m.getScope().orElse(null) == node) {
            if (m.getNameAsString().equals("finish")) {
                int dot = finishDotOffset(m);
                if (dot < 0) {
                    return null;
                }
                return new Chain(this, creation.getType().getNameAsString(), name.asString(),
                    List.copyOf(calls), dot, whitespaceBefore(dot));
            }
            if (m.getArguments().size() == 1) {
                Expression arg = m.getArgument(0);
                int start = startOf(arg);
                int end = endOf(arg);
                calls.add(new Call(m.getNameAsString(), start, end, text.substring(start, end),
                    Value.of(arg)));
            } else {
                calls.add(new Call(m.getNameAsString(), -1, -1, m.getArguments().toString(),
                    null));
            }
            node = m;
        }
        return null;
    }

    /** Offset of the {@code .} token before the method name of {@code call}. */
    private int finishDotOffset(MethodCallExpr call) {
        Optional<JavaToken> token =
            call.getName().getTokenRange().map(r -> r.getBegin()).flatMap(JavaToken::getPreviousToken);
        while (token.isPresent() && token.get().getCategory().isWhitespaceOrComment()) {
            token = token.get().getPreviousToken();
        }
        if (token.isEmpty() || !token.get().getText().equals(".")
            || token.get().getRange().isEmpty()) {
            return -1;
        }
        return offset(token.get().getRange().get().begin);
    }

    /** The run of whitespace characters (no comments) ending at {@code offset}. */
    private String whitespaceBefore(int offset) {
        int start = offset;
        while (start > 0 && Character.isWhitespace(text.charAt(start - 1))) {
            start--;
        }
        return text.substring(start, offset);
    }

    private BuilderInfo builderFrom(ConstructorDeclaration ctor, AnnotationExpr annotation) {
        String builderType = ctor.getNameAsString() + "Builder";
        Expression value = annotationValue(annotation);
        if (value instanceof StringLiteralExpr s) {
            builderType = s.asString();
        }
        Map<String, Value> defaults = new HashMap<>();
        for (Parameter param : ctor.getParameters()) {
            Optional<AnnotationExpr> optional = param.getAnnotationByName("OptionalField");
            if (optional.isEmpty()
                || !(annotationValue(optional.get()) instanceof StringLiteralExpr def)) {
                continue;
            }
            // The default is Java source, e.g. "0.0" or "false".
            try {
                Expression expr = new JavaParser().parseExpression(def.asString()).getResult()
                    .orElse(null);
                Value v = expr == null ? null : Value.of(expr);
                if (v != null) {
                    defaults.put(param.getNameAsString(), v);
                }
            } catch (RuntimeException e) {
                // Not a literal default; leave it unknown.
            }
        }
        return new BuilderInfo(builderType, defaults);
    }

    private static Expression annotationValue(AnnotationExpr annotation) {
        if (annotation instanceof SingleMemberAnnotationExpr single) {
            return single.getMemberValue();
        }
        if (annotation instanceof NormalAnnotationExpr normal) {
            return normal.getPairs().stream().filter(p -> p.getNameAsString().equals("value"))
                .map(p -> p.getValue()).findFirst().orElse(null);
        }
        return null;
    }

}
