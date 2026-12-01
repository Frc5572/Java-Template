package frc.tuner.source;

import java.math.BigDecimal;
import com.github.javaparser.ast.expr.BooleanLiteralExpr;
import com.github.javaparser.ast.expr.DoubleLiteralExpr;
import com.github.javaparser.ast.expr.EnclosedExpr;
import com.github.javaparser.ast.expr.Expression;
import com.github.javaparser.ast.expr.IntegerLiteralExpr;
import com.github.javaparser.ast.expr.LongLiteralExpr;
import com.github.javaparser.ast.expr.StringLiteralExpr;
import com.github.javaparser.ast.expr.UnaryExpr;

/** A tunable value: a {@code double}, {@code boolean}, or {@code String}. */
public sealed interface Value {

    /** Java source for this value, e.g. {@code 0.25}, {@code true}, {@code "abc"}. */
    String toJava();

    /** A double value. Record equality uses {@link Double#compare}, so NaN equals NaN. */
    record DoubleValue(double value) implements Value {
        @Override
        public String toJava() {
            if (Double.isNaN(value)) {
                return "Double.NaN";
            }
            if (Double.isInfinite(value)) {
                return value > 0 ? "Double.POSITIVE_INFINITY" : "Double.NEGATIVE_INFINITY";
            }
            String s = BigDecimal.valueOf(value).stripTrailingZeros().toPlainString();
            return s.contains(".") ? s : s + ".0";
        }

        @Override
        public String toString() {
            return toJava();
        }
    }

    /** A boolean value. */
    record BooleanValue(boolean value) implements Value {
        @Override
        public String toJava() {
            return Boolean.toString(value);
        }

        @Override
        public String toString() {
            return toJava();
        }
    }

    /** A string value. */
    record StringValue(String value) implements Value {
        @Override
        public String toJava() {
            StringBuilder sb = new StringBuilder("\"");
            for (char c : value.toCharArray()) {
                switch (c) {
                    case '"' -> sb.append("\\\"");
                    case '\\' -> sb.append("\\\\");
                    case '\n' -> sb.append("\\n");
                    case '\r' -> sb.append("\\r");
                    case '\t' -> sb.append("\\t");
                    default -> {
                        if (c < 0x20) {
                            sb.append(String.format("\\u%04x", (int) c));
                        } else {
                            sb.append(c);
                        }
                    }
                }
            }
            return sb.append('"').toString();
        }

        @Override
        public String toString() {
            return value;
        }
    }

    /**
     * The value of a literal expression: a number (optionally negated or parenthesized),
     * {@code true}/{@code false}, or a string. Returns null for anything else, such as an
     * arithmetic expression or a reference to another constant.
     */
    static Value of(Expression expr) {
        while (expr instanceof EnclosedExpr e) {
            expr = e.getInner();
        }
        if (expr instanceof UnaryExpr u) {
            boolean negate = u.getOperator() == UnaryExpr.Operator.MINUS;
            if ((negate || u.getOperator() == UnaryExpr.Operator.PLUS)
                && of(u.getExpression()) instanceof DoubleValue d) {
                return new DoubleValue(negate ? -d.value() : d.value());
            }
            return null;
        }
        try {
            if (expr instanceof DoubleLiteralExpr d) {
                return new DoubleValue(d.asDouble());
            }
            if (expr instanceof IntegerLiteralExpr i) {
                return new DoubleValue(i.asNumber().doubleValue());
            }
            if (expr instanceof LongLiteralExpr l) {
                return new DoubleValue(l.asNumber().doubleValue());
            }
        } catch (NumberFormatException e) {
            return null;
        }
        if (expr instanceof BooleanLiteralExpr b) {
            return new BooleanValue(b.getValue());
        }
        if (expr instanceof StringLiteralExpr s) {
            return new StringValue(s.asString());
        }
        return null;
    }

}
